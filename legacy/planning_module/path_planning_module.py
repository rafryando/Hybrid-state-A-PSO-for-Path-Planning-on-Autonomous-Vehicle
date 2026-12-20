"""
Fasad modul path planning untuk tim AEV.

Alur tim:
    1. Integrasi memanggil plan_global(pose, goal) sebelum mobil bergerak.
       Rute (waypoint x, y, heading) diteruskan ke modul kendali.
    2. Vision mendeteksi obstakel -> integrasi mengirim STOP/HOLD ke kendali
       lalu memanggil replan(pose, [ObstacleReport, ...]).
    3. Modul ini mencoba replan LOKAL (pose -> titik rejoin di rute aktif
       setelah obstakel). Bila gagal / melewati anggaran waktu, replan
       GLOBAL penuh ke goal. Bila tetap gagal -> NO_PATH (mobil tetap HOLD).

Semua komponen planner (primitive, footprint, validasi kinematika 4WIS,
heuristik grid) memakai konfigurasi yang sama dengan
visualize_hybrid_astar_trajectory.py.

File ini bagian dari paket planning_module dan TIDAK dijalankan langsung.
Pakai dari root proyek, misalnya:
    python examples/demo_path_planning_module.py --segmen-s2
    python -m pytest test_planning_module.py
"""

if __name__ == "__main__" and not __package__:
    raise SystemExit(
        "path_planning_module.py tidak bisa dijalankan langsung "
        "(bagian dari paket planning_module).\n"
        "Jalankan dari folder root proyek 'Test Simulation - Copy', misalnya:\n"
        "    python examples\\demo_path_planning_module.py --segmen-s2\n"
        "    python -m pytest test_planning_module.py -q"
    )

import io
import contextlib
import math
import time

import visualize_hybrid_astar_trajectory as v

from planning.collision_checker import CollisionChecker
from planning.motion_primitives import MotionPrimitive, MotionPrimitiveGenerator
from planning.node import HybridAStarNode
from planning.state import VehicleState

from .messages import (
    GoalRequest,
    RouteResponse,
    STATUS_INVALID_REQUEST,
    STATUS_NO_PATH,
    STATUS_OK,
    STATUS_START_IN_COLLISION,
    Waypoint,
    normalize_angle,
)
from .global_route import (
    arc_lengths,
    coarse_grid_path,
    feasible_goal,
    point_and_direction,
    select_subgoals,
)
from .obstacles import ObstacleMap
from .pso_smoother import PSOPathSmoother


class _DeadlineExceeded(Exception):
    pass


class PathPlanningModule:
    """
    Parameter:
        campus            : CampusData (default: dimuat dari peta kampus).
        environment       : EnvironmentMap tanpa checkpoint (untuk uji);
                            dipakai bila campus tidak diberikan.
        obstacle_margin   : jarak aman (m) di sekeliling obstakel vision.
        rejoin_after      : jarak (m) di rute setelah obstakel tempat
                            replan lokal bergabung kembali ke rute.
        local_time_budget : batas waktu (s) replan lokal sebelum pindah
                            ke replan global. None = tanpa batas.
        local_max_iterations, global_max_iterations : batas iterasi.
        segment_length    : panjang segmen (m) rute global jarak jauh.
        segment_max_iterations : batas iterasi per segmen.
        pso_smoothing     : haluskan jalur Hybrid A* dengan PSO sebelum
                            diterbitkan (lihat pso_smoother.py). Bila hasil
                            PSO tidak lolos validasi, jalur Hybrid A* dipakai.
        pso_params        : PSOParameters (None = nilai default).
    """

    # Ujung rantai yang disambung ulang boleh bergeser sejauh ini (m)
    # dari goal rute lama; lebih dari itu -> replan global.
    REANCHOR_GOAL_TOLERANCE = 1.0

    def __init__(
        self,
        campus=None,
        environment=None,
        obstacle_margin=1.0,
        rejoin_after=10.0,
        local_time_budget=0.5,
        local_max_iterations=5000,
        global_max_iterations=None,
        segment_length=40.0,
        segment_max_iterations=20000,
        pso_smoothing=True,
        pso_params=None,
    ):

        if campus is None and environment is None:
            with contextlib.redirect_stdout(io.StringIO()):
                campus = v.create_environment()

        self.campus = campus
        self.environment = campus.environment if campus is not None else environment

        self.rejoin_after = float(rejoin_after)
        self.local_time_budget = local_time_budget
        self.local_max_iterations = int(local_max_iterations)
        self.global_max_iterations = int(
            global_max_iterations or v.MAX_ITERATIONS
        )
        self.segment_length = float(segment_length)
        self.segment_max_iterations = int(segment_max_iterations)

        self.obstacles = ObstacleMap(self.environment, margin=obstacle_margin)

        # Checker untuk VALIDASI trajektori: margin aman asli.
        self.validation_checker = CollisionChecker(
            environment=self.environment,
            vehicle_length=v.VEHICLE_LENGTH,
            vehicle_width=v.VEHICLE_WIDTH,
            safety_margin=v.SAFETY_MARGIN,
        )

        # Checker untuk PERENCANAAN: Hybrid A* memeriksa footprint tiap
        # collision_check_step (0.25 m) sepanjang primitive, sedangkan
        # TrajectoryValidator tiap 0.05 m. Di antara dua sampel planner
        # bodi bergeser <= setengah langkah, jadi margin planner ditambah
        # setengah langkah: rute yang lolos planner dijamin tetap menjaga
        # margin asli di sepanjang gerak (sebelumnya rute 36 -> 26 lolos
        # planner tetapi ditolak validator karena menyerempet tepi jalan).
        self.planning_margin_extra = v.get_collision_check_step(self.environment) / 2.0

        self.checker = CollisionChecker(
            environment=self.environment,
            vehicle_length=v.VEHICLE_LENGTH,
            vehicle_width=v.VEHICLE_WIDTH,
            safety_margin=v.SAFETY_MARGIN + self.planning_margin_extra,
        )

        self.generator = MotionPrimitiveGenerator(
            speed=v.PRIMITIVE_SPEED,
            duration=v.PRIMITIVE_DURATION,
            rotation_rate=v.PRIMITIVE_ROTATION_RATE,
            diagonal_angles=v.PRIMITIVE_DIAGONAL_ANGLES,
        )

        # Heading hanya berubah lewat zero-turn dengan langkah tetap,
        # jadi heading yang bisa dicapai = heading start + k * langkah.
        self.rotation_step = (
            self.generator.rotation_rate * self.generator.duration
        )

        self.vehicle_model = v.create_vehicle_model()

        self.sequence_validator = v.create_sequence_validator(
            self.vehicle_model
        )

        self.smoother = (
            PSOPathSmoother(
                self.environment,
                self.vehicle_model,
                self.validation_checker,
                speed=v.PRIMITIVE_SPEED,
                params=pso_params,
            )
            if pso_smoothing
            else None
        )

        # _route        : waypoint yang DITERBITKAN (hasil PSO bila lolos)
        # _raw_route    : waypoint Hybrid A* (selaras indeks dengan _route_nodes)
        # _route_nodes  : node Hybrid A* (geometri untuk replan & re-anchor)
        self._route = ()
        self._raw_route = ()
        self._route_nodes = ()
        self._trajectory = None
        self._trajectory_validation = None
        self.last_pso = None
        self._goal_xy = None
        self._goal_heading = None
        self._last_goal_heading = None
        self._last_goal_xy = None
        self._route_id = 0

        self.last_statistics = {}
        self.last_planner = None

    # ========================================================
    # API PUBLIK
    # ========================================================

    def plan_global(self, pose, goal):
        """
        Rute global dari pose mobil ke goal (GoalRequest).
        Dipanggil sebelum mobil bergerak.
        """

        t0 = time.perf_counter()

        try:
            gx, gy = self._resolve_goal(goal)
        except (KeyError, ValueError) as error:
            return self._response(
                STATUS_INVALID_REQUEST, False, (), t0, str(error)
            )

        # None -> heading goal mengikuti arah jalan di goal (dari rute kasar).
        desired = goal.heading

        if self._start_collides(pose):
            return self._response(
                STATUS_START_IN_COLLISION, False, (), t0,
                "Pose start bertabrakan dengan peta/obstakel.",
            )

        path, reason = self._plan_to_goal(pose, gx, gy, desired)

        if path is None:
            return self._response(STATUS_NO_PATH, False, (), t0, reason)

        # Simpan goal yang benar-benar dipakai (mungkin sudah digeser).
        self._goal_xy = self._last_goal_xy
        self._goal_heading = self._last_goal_heading

        return self._publish(path, False, t0, f"Rute global ({reason}).")

    def replan(self, pose, obstacle_reports):
        """
        Replan setelah vision melaporkan obstakel. Mobil diasumsikan
        sedang HOLD di 'pose' (dikirim integrasi bersama laporan obstakel).
        """

        t0 = time.perf_counter()

        if not self._route or self._goal_xy is None:
            return self._response(
                STATUS_INVALID_REQUEST, True, (), t0,
                "Belum ada rute aktif; panggil plan_global dulu.",
            )

        for report in obstacle_reports:
            self.obstacles.add(report, pose)

        if self._start_collides(pose):
            return self._response(
                STATUS_START_IN_COLLISION, True, (), t0,
                "Pose mobil berada di dalam zona aman obstakel.",
            )

        # Geometri replan memakai rute Hybrid A* (node), tetapi rute yang
        # benar-benar diikuti mobil adalah rute terbit (hasil PSO): keduanya
        # diperiksa terhadap obstakel.
        route = self._raw_route
        nodes = self._route_nodes
        i0 = self._nearest_index(route, pose)
        blocked = self._blocked_indices(route, i0)

        published = self._route
        p0 = self._nearest_index(published, pose)
        blocked_published = self._blocked_indices(published, p0)

        if not blocked and not blocked_published:
            return self._publish_waypoints(
                published[p0:], True, t0,
                "Obstakel tidak memotong sisa rute; rute lama tetap dipakai.",
            )

        if not blocked:
            # Hanya rute terbit yang terhalang: tandai node terdekatnya.
            blocked = sorted({
                i0 + self._nearest_index(route[i0:], published[k])
                for k in blocked_published
            })

        reasons = []
        j = self._rejoin_index(route, blocked)

        # Pose di kurva PSO punya heading sembarang, sedangkan Hybrid A*
        # hanya memutar per 30 deg dari heading start: tanpa penyelarasan
        # mobil tak bisa lagi sejajar jalan dan pencarian membengkak
        # (S2: 0.3 s -> 32 s). Putar di tempat ke heading rute Hybrid A*
        # terdekat lebih dulu.
        prefix, start = self._aligned_start(pose, route[i0].heading)
        if start is None:
            prefix, start = (), self._start_state(pose)

        if j is not None:

            rejoin = route[j]

            path, reason, planner = self._search_states(
                start, rejoin.x, rejoin.y, rejoin.heading,
                max_iterations=self.local_max_iterations,
                time_budget=self.local_time_budget,
            )

            if path is not None:

                tail = self._reanchor(planner, path[-1], nodes[j + 1:])

                if tail is not None:
                    return self._publish(
                        self._with_prefix(prefix, path) + tail, True, t0,
                        f"Replan lokal, bergabung kembali di waypoint {j} "
                        f"(rute lama indeks).",
                    )

                reasons.append(
                    "lokal ditemukan tetapi sisa rute tidak bisa "
                    "disambung ulang (tabrakan/menyimpang dari goal)"
                )

            else:
                reasons.append(f"lokal gagal ({reason})")

        else:
            reasons.append("tidak ada titik rejoin bebas setelah obstakel")

        gx, gy = self._goal_xy

        path, reason = self._plan_to_goal(
            pose, gx, gy, self._goal_heading, start=start, prefix=prefix
        )

        if path is None:
            reasons.append(f"global gagal ({reason})")
            return self._response(
                STATUS_NO_PATH, True, (), t0, "; ".join(reasons)
            )

        reasons.append(f"replan global ke goal ({reason})")

        return self._publish(path, True, t0, "; ".join(reasons))

    def clear_obstacles(self):
        self.obstacles.clear()

    def active_route(self):
        return self._route

    def active_trajectory(self):
        """
        (Trajectory, hasil validasi) rute terbit hasil PSO, atau (None, None)
        bila PSO dimatikan/ditolak (rute terbit = node Hybrid A*).
        """

        return self._trajectory, self._trajectory_validation

    def active_path(self):
        """
        Node Hybrid A* rute aktif (HybridAStarNode, berisi primitive dan
        sudut roda). Untuk membangun/memvalidasi trajektori dan
        visualisasi; BUKAN bagian pesan antarmodul. Indeksnya selaras
        dengan active_route().
        """

        return self._route_nodes

    # ========================================================
    # PENCARIAN
    # ========================================================

    def reachable_heading(self, start_heading, desired_heading):
        """
        Heading terdekat dengan desired yang bisa dicapai dari start
        (start + k * langkah zero-turn). Tanpa ini goal bisa mustahil
        dicapai dalam toleransi orientasi bila heading start tidak
        kebetulan berada di kisi yang sama.
        """

        step = self.rotation_step
        k = round(normalize_angle(desired_heading - start_heading) / step)

        return normalize_angle(start_heading + k * step)

    def _plan_to_goal(self, pose, gx, gy, desired_heading, start=None, prefix=()):
        """
        Rute global pose -> goal. Rute pendek: satu pencarian Hybrid A*.
        Rute panjang: rute kasar pada grid -> subgoal tiap segment_length
        m -> Hybrid A* per segmen, dirantai dari state akhir segmen
        sebelumnya (lihat global_route.py).

        Return (tuple node, keterangan) atau (None, alasan gagal).
        """

        coarse = coarse_grid_path(
            self.environment,
            min(self.checker.half_length, self.checker.half_width),
            (pose.x, pose.y),
            (gx, gy),
        )

        if coarse is None:
            return None, "goal tidak terjangkau pada occupancy grid"

        if desired_heading is None:
            s = arc_lengths(coarse)
            _, _, desired_heading = point_and_direction(
                coarse, s, max(s[-1] - 2.5, 0.0)
            )

        self._last_goal_heading = desired_heading

        # Goal harus muat untuk footprint pada heading yang benar-benar
        # dipakai (kisi rotasi heading start).
        start = start if start is not None else self._start_state(pose)
        goal_theta = self.reachable_heading(start.theta, desired_heading)
        placed = feasible_goal(coarse, self.checker, goal_theta)

        if placed is None:
            return None, (
                "goal tidak muat untuk footprint kendaraan dan tidak ada "
                "posisi layak dalam 15 m sebelumnya"
            )

        gx, gy, shift = placed
        self._last_goal_xy = (gx, gy)
        note = f", goal digeser {shift:.1f} m ke posisi layak" if shift > 1e-6 else ""

        subgoals, length = select_subgoals(
            coarse, self.checker, self.segment_length
        )

        if not subgoals:
            path, reason, _ = self._search_states(
                start, gx, gy, desired_heading,
                max_iterations=self.global_max_iterations,
                time_budget=None,
            )
            if path is None:
                return None, reason
            return self._with_prefix(prefix, path), f"langsung, jalur grid {length:.0f} m{note}"

        nodes = []
        current = start
        total_iterations = 0
        segment_iterations = []
        targets = [(x, y, h) for x, y, h in subgoals] + [(gx, gy, desired_heading)]

        for index, (tx, ty, th) in enumerate(targets, start=1):

            path, reason, _ = self._search_states(
                current, tx, ty, th,
                max_iterations=self.segment_max_iterations,
                time_budget=None,
            )

            total_iterations += self.last_statistics.get("iterations", 0)
            segment_iterations.append(self.last_statistics.get("iterations", 0))

            if path is None:
                self.last_statistics = dict(
                    self.last_statistics,
                    iterations=total_iterations,
                    segment_iterations=segment_iterations,
                )
                return None, (
                    f"segmen {index}/{len(targets)} gagal: {reason} "
                    f"(jalur grid {length:.0f} m)"
                )

            nodes.extend(path if not nodes else path[1:])
            current = path[-1].state

        self.last_statistics = dict(
            self.last_statistics,
            iterations=total_iterations,
            segments=len(targets),
            segment_iterations=segment_iterations,
        )

        return self._with_prefix(prefix, nodes), (
            f"{len(targets)} segmen, jalur grid {length:.0f} m{note}"
        )

    def _aligned_start(self, pose, target_heading):
        """
        Putar di tempat dari heading pose ke target_heading (primitive
        zero-turn dengan sudut khusus, divalidasi kinematika & tabrakan).
        Return (prefix_node, state_awal_pencarian); prefix kosong bila
        tidak perlu diputar; (None, None) bila rotasi bertabrakan.
        """

        start = self._start_state(pose)
        delta = normalize_angle(target_heading - pose.heading)

        if abs(delta) < 1e-3:
            return (), start

        rate = self.generator.rotation_rate
        primitive = MotionPrimitive(
            name="zero_turn_align",
            direction="zero_turn_ccw" if delta > 0 else "zero_turn_cw",
            speed=0.0,
            duration=abs(delta) / rate,
            angular_velocity=math.copysign(rate, delta),
        )

        planner = v.create_planner(
            self.generator, self.checker, self.sequence_validator,
            self.environment, use_heuristic_cache=False,
        )

        successor = self.generator.generate_successor(start, primitive)
        validated, _ = planner.validate_successor_steering(
            current_state=start, successor_state=successor, primitive=primitive,
        )

        if validated is None or planner.is_motion_collision(
            start_state=start, end_state=validated, primitive=primitive,
        ):
            return None, None

        first = HybridAStarNode(state=start)
        aligned = HybridAStarNode(
            state=validated,
            g_cost=planner.calculate_transition_cost(primitive),
            parent=first,
            primitive=primitive,
        )

        return (first, aligned), validated

    @staticmethod
    def _with_prefix(prefix, path):
        """Gabung node penyelarasan dengan path yang dimulai dari state akhirnya."""

        path = tuple(path)
        return tuple(prefix) + path[1:] if prefix else path

    def _start_state(self, pose):

        return VehicleState(
            x=pose.x,
            y=pose.y,
            theta=pose.heading,
            # Asumsi: mobil berhenti dengan roda lurus saat (re)plan.
            steering_angles=v.INITIAL_STEERING,
        )

    def _search(self, pose, gx, gy, desired_heading, max_iterations, time_budget):

        return self._search_states(
            self._start_state(pose), gx, gy, desired_heading,
            max_iterations, time_budget,
        )

    def _search_states(self, start, gx, gy, desired_heading,
                       max_iterations, time_budget):

        goal = VehicleState(
            x=gx,
            y=gy,
            theta=self.reachable_heading(start.theta, desired_heading),
        )

        planner = v.create_planner(
            self.generator,
            self.checker,
            self.sequence_validator,
            self.environment,
            use_heuristic_cache=False,
        )

        planner.max_iterations = int(max_iterations)

        if time_budget is not None:
            self._attach_deadline(planner, time_budget)

        try:
            path = planner.search(start, goal)
            reason = "" if path is not None else (
                f"tidak ada jalur dalam {planner.iterations} iterasi"
            )
        except _DeadlineExceeded:
            path = None
            reason = f"melewati anggaran waktu {time_budget:.2f} s"

        self.last_statistics = planner.get_statistics()
        self.last_planner = planner

        return path, reason, planner

    def _reanchor(self, planner, anchor, old_nodes):
        """
        Jalankan ulang urutan primitive rute lama (old_nodes) mulai dari
        node 'anchor' (ujung path lokal). Ujung path lokal hanya berada
        dalam toleransi goal (<= 0.5 m / 5 deg) dari waypoint rejoin, jadi
        menyambung node lama apa adanya meninggalkan lompatan yang ditolak
        TrajectoryBuilder. Rantai baru kontinu, divalidasi kinematika dan
        tabrakan langkah demi langkah.

        Return tuple node, atau None bila ada langkah tak layak/bertabrakan
        atau ujungnya menyimpang > REANCHOR_GOAL_TOLERANCE dari goal lama
        (terjadi bila heading pose tidak berada di kisi rotasi rute lama).
        """

        if not old_nodes:
            return ()

        chain = []
        current = anchor

        for old in old_nodes:

            primitive = old.primitive

            successor = self.generator.generate_successor(
                current.state, primitive
            )

            validated, _ = planner.validate_successor_steering(
                current_state=current.state,
                successor_state=successor,
                primitive=primitive,
            )

            if validated is None:
                return None

            if planner.is_motion_collision(
                start_state=current.state,
                end_state=validated,
                primitive=primitive,
            ):
                return None

            node = HybridAStarNode(
                state=validated,
                g_cost=current.g_cost + planner.calculate_transition_cost(primitive),
                h_cost=0.0,
                parent=current,
                primitive=primitive,
            )

            chain.append(node)
            current = node

        end, old_end = chain[-1].state, old_nodes[-1].state

        if end.distance_to(old_end) > self.REANCHOR_GOAL_TOLERANCE:
            return None

        return tuple(chain)

    @staticmethod
    def _attach_deadline(planner, budget):

        deadline = time.perf_counter() + budget
        original = planner.is_goal_reached

        def is_goal_reached(state, goal):
            if time.perf_counter() > deadline:
                raise _DeadlineExceeded()
            return original(state, goal)

        planner.is_goal_reached = is_goal_reached

    # ========================================================
    # GEOMETRI RUTE
    # ========================================================

    def _resolve_goal(self, goal):

        if not isinstance(goal, GoalRequest):
            raise ValueError("goal harus GoalRequest.")

        if goal.checkpoint_id is not None:
            if self.campus is None:
                raise ValueError("Goal berupa checkpoint butuh data kampus.")
            checkpoint = self.campus.get_checkpoint(goal.checkpoint_id)
            return checkpoint.x, checkpoint.y

        return goal.x, goal.y

    def _start_collides(self, pose):
        return self.checker.is_pose_collision(pose.x, pose.y, pose.heading)

    @staticmethod
    def _nearest_index(route, pose):

        return min(
            range(len(route)),
            key=lambda i: math.hypot(route[i].x - pose.x, route[i].y - pose.y),
        )

    def _blocked_indices(self, route, start_index):
        """Indeks waypoint (dan titik tengah ke waypoint berikutnya) yang
        bertabrakan dengan peta + obstakel saat ini."""

        blocked = []

        for i in range(start_index, len(route)):

            w = route[i]

            if self.checker.is_pose_collision(w.x, w.y, w.heading):
                blocked.append(i)
                continue

            if i + 1 < len(route):
                n = route[i + 1]
                if self.checker.is_pose_collision(
                    (w.x + n.x) / 2.0, (w.y + n.y) / 2.0, n.heading
                ):
                    blocked.append(i)

        return blocked

    def _rejoin_index(self, route, blocked):
        """Waypoint pertama >= rejoin_after m setelah obstakel terakhir
        yang memotong rute, dan bebas tabrakan."""

        last = max(blocked)
        blocked_set = set(blocked)
        distance = 0.0

        for j in range(last + 1, len(route)):

            distance += math.hypot(
                route[j].x - route[j - 1].x, route[j].y - route[j - 1].y
            )

            if distance >= self.rejoin_after and j not in blocked_set:
                return j

        return None

    @staticmethod
    def _path_to_waypoints(path):

        return tuple(
            Waypoint(
                x=node.state.x,
                y=node.state.y,
                heading=normalize_angle(node.state.theta),
            )
            for node in path
        )

    # ========================================================
    # RESPON
    # ========================================================

    def _publish(self, nodes, is_replan, t0, message):
        """
        Jadikan rantai node sebagai rute aktif. Bila PSO aktif, jalur
        dihaluskan dan trajektorinya divalidasi; waypoint terbit diambil
        dari trajektori PSO yang lolos, selain itu dari node Hybrid A*.
        """

        self._route_nodes = tuple(nodes)
        self._raw_route = self._path_to_waypoints(self._route_nodes)
        self._trajectory = None
        self._trajectory_validation = None
        self.last_pso = None

        planning_time = time.perf_counter() - t0
        published = self._raw_route

        if self.smoother is not None and len(self._route_nodes) > 1:

            published, note = self._smooth_route()
            message = f"{message} {note}"

        message = f"{message} [planning {planning_time:.2f} s]"

        return self._publish_waypoints(published, is_replan, t0, message)

    def _smooth_route(self):

        import numpy as np

        xy = np.array([[n.state.x, n.state.y] for n in self._route_nodes])
        result = self.smoother.smooth(xy, self._route_nodes[0].state.theta)
        self.last_pso = result

        if not result.ok:
            return self._raw_route, f"PSO dilewati ({result.message}); rute Hybrid A* dipakai."

        validation = v.validate_trajectory(
            result.trajectory, self.vehicle_model,
            self.validation_checker, self.environment,
        )

        if not validation["valid"]:
            return self._raw_route, (
                "PSO ditolak validator "
                f"({'; '.join(str(x) for x in validation['violations'][:2])}); "
                "rute Hybrid A* dipakai."
            )

        self._trajectory = result.trajectory
        self._trajectory_validation = validation

        points = result.trajectory.points
        step = max(int(round(1.0 / (self.smoother.speed * 0.1))), 1)
        picked = list(points[::step])
        if picked[-1] is not points[-1]:
            picked.append(points[-1])

        waypoints = tuple(
            Waypoint(x=p.x, y=p.y, heading=normalize_angle(p.theta))
            for p in picked
        )

        return waypoints, (
            f"PSO: biaya {result.cost_reference:.1f} -> {result.cost_optimized:.1f}, "
            f"{result.pso_time_s:.2f} s."
        )

    def _publish_waypoints(self, waypoints, is_replan, t0, message):

        self._route = tuple(waypoints)
        self._route_id += 1

        return RouteResponse(
            status=STATUS_OK,
            route_id=self._route_id,
            is_replan=is_replan,
            waypoints=self._route,
            compute_time_s=round(time.perf_counter() - t0, 4),
            message=message,
        )

    def _response(self, status, is_replan, waypoints, t0, message):

        return RouteResponse(
            status=status,
            route_id=self._route_id,
            is_replan=is_replan,
            waypoints=waypoints,
            compute_time_s=round(time.perf_counter() - t0, 4),
            message=message,
        )
