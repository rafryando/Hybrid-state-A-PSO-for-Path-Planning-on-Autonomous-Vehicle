"""
Eksperimen kelayakan waktu: Hybrid A* sebagai LOCAL replanner.

Skenario S1/S2 diambil dari pengujian DWA BAB 4.2 kakak tingkat
(peta kampus & frame koordinat yang sama, rute 36 -> 26):

    S1: obstacle (-338.7, 279.8) m, jalan 11.0 m
    S2: obstacle (-312.8, 468.1) m, jalan 10.0 m
    obstacle = cakram radius 2.0 m (obstacle_size kakak tingkat)

Untuk tiap skenario:
    - start  = titik di lintasan global sejauh D m SEBELUM obstacle
               (D = jarak deteksi), heading = arah lintasan.
    - goal   = titik rejoin REJOIN m SETELAH obstacle, heading = start.
    - obstacle ditanam ke occupancy grid, heuristik grid dibangun ulang
      (biaya ini ikut dihitung, karena terjadi juga saat replanning nyata).

Varian primitive:
    A = set default + diagonal 30 deg   (konfigurasi sekarang)
    B = set default tanpa diagonal      (forward/reverse/crab/zero-turn)
    + baseline tanpa obstacle untuk varian A.

Anggaran waktu acuan: 0.5 s per replanning (lihat analisis), sisa
anggaran setelah Hybrid A* = jatah PSO.

Jalankan dari root proyek:
    python experiments/local_replan_timing.py
"""

import argparse
import csv
import math
import os
import statistics
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.chdir(ROOT)

import matplotlib                                         # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt                           # noqa: E402

import config                                             # noqa: E402
import visualize_hybrid_astar_trajectory as v             # noqa: E402
from planning.collision_checker import CollisionChecker   # noqa: E402
from planning.grid_heuristic import GridDistanceHeuristic  # noqa: E402
from planning.motion_primitives import MotionPrimitiveGenerator  # noqa: E402
from planning.state import VehicleState                   # noqa: E402
from planning.state_discretization import StateDiscretizer  # noqa: E402
from planning_module.obstacles import stamp_disk          # noqa: E402


DEFAULT_SENIOR_RESULTS = Path(
    r"D:\Kuliah\Sem7\TA BYD\Path Planning BYD BUDGET\OLD\ROS"
    r"\hasil_project_home_20260723_220443\hasil_uji_4_2\global_paths"
)

SCENARIOS = {
    "S1": {"obstacle": (-338.7, 279.8), "road_width_m": 11.0},
    "S2": {"obstacle": (-312.8, 468.1), "road_width_m": 10.0},
}

OBSTACLE_RADIUS = 2.0          # m, sama dengan kakak tingkat
DETECTION_DISTANCES = (30.0, 20.0, 15.0)   # m sebelum obstacle
REJOIN_AFTER = 10.0            # m setelah pusat obstacle
TIME_BUDGET_S = 0.5            # s per replanning (target)
REPEATS = 3                    # ulangan pengukuran waktu (planner deterministik)

VARIANTS = {
    "A_diagonal30": (math.radians(30.0),),
    "B_no_diagonal": (),
}


# ============================================================
# LINTASAN GLOBAL (milik kakak tingkat)
# ============================================================

def load_polyline(path):

    with open(path, newline="", encoding="utf-8") as f:
        pts = [(float(r["x"]), float(r["y"])) for r in csv.DictReader(f)]

    s = [0.0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        s.append(s[-1] + math.hypot(x1 - x0, y1 - y0))

    return np.asarray(pts), np.asarray(s)


def point_at(pts, s, target):

    target = min(max(target, 0.0), s[-1])
    i = int(np.searchsorted(s, target, side="right") - 1)
    i = min(max(i, 0), len(pts) - 2)
    seg = s[i + 1] - s[i]
    t = 0.0 if seg < 1e-9 else (target - s[i]) / seg
    p0, p1 = pts[i], pts[i + 1]
    xy = p0 + t * (p1 - p0)

    # Heading dari tangen rata-rata +-3 m (lebih stabil dari 1 segmen).
    a = interp(pts, s, target - 3.0)
    b = interp(pts, s, target + 3.0)
    heading = math.atan2(b[1] - a[1], b[0] - a[0])

    return float(xy[0]), float(xy[1]), heading


def interp(pts, s, target):

    target = min(max(target, 0.0), s[-1])
    return np.array([
        np.interp(target, s, pts[:, 0]),
        np.interp(target, s, pts[:, 1]),
    ])


def closest_arc_length(pts, s, xy):

    best_d, best_s = math.inf, 0.0

    for i in range(len(pts) - 1):
        p0, p1 = pts[i], pts[i + 1]
        d = p1 - p0
        L2 = float(d @ d)
        t = 0.0 if L2 < 1e-12 else float(np.clip((xy - p0) @ d / L2, 0, 1))
        q = p0 + t * d
        dist = float(np.hypot(*(xy - q)))
        if dist < best_d:
            best_d = dist
            best_s = s[i] + t * math.sqrt(L2)

    return best_s, best_d


# ============================================================
# OBSTACLE & GEOMETRI
# ============================================================

# stamp_disk ada di planning_module.obstacles (satu implementasi
# untuk eksperimen dan modul path planning).


def body_polygon(x, y, theta, length, width):

    hl, hw = length / 2.0, width / 2.0
    c, s_ = math.cos(theta), math.sin(theta)
    corners = [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]
    return [(x + c * a - s_ * b, y + s_ * a + c * b) for a, b in corners]


def point_polygon_distance(px, py, poly):

    inside = False
    n = len(poly)
    best = math.inf

    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        if (y0 > py) != (y1 > py):
            xc = x0 + (py - y0) * (x1 - x0) / (y1 - y0)
            if px < xc:
                inside = not inside
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
        best = min(best, math.hypot(px - (x0 + t * dx), py - (y0 + t * dy)))

    return -best if inside else best


def path_samples(path, generator, steps=10):

    states = [path[0].state]

    for prev, node in zip(path, path[1:]):
        if node.primitive is None:
            states.append(node.state)
            continue
        states.extend(
            generator.sample_trajectory(prev.state, node.primitive, steps)[1:]
        )

    return states


def steering_group(primitive):

    if primitive.direction in ("forward", "reverse"):
        return "longitudinal"
    return primitive.name


# ============================================================
# PLANNER
# ============================================================

def build_planner(environment, generator, sequence_validator, checker):

    t0 = time.perf_counter()

    heuristic = GridDistanceHeuristic(
        environment,
        # Sama dengan create_planner(): radius lingkaran dalam footprint.
        inflation_radius=min(checker.half_length, checker.half_width),
        extra_radius=v.GRID_HEURISTIC_EXTRA_RADIUS,
    )

    build_s = time.perf_counter() - t0

    planner = v.ObstacleAwareHybridAStar(
        grid_heuristic=heuristic,
        steering_change_penalty=v.STEERING_CHANGE_PENALTY,
        heuristic_weight=v.HEURISTIC_WEIGHT,
        discretizer=StateDiscretizer(
            xy_resolution=v.SEARCH_XY_RESOLUTION,
            theta_resolution=v.SEARCH_THETA_RESOLUTION,
            steering_resolution=v.SEARCH_STEERING_RESOLUTION,
        ),
        motion_generator=generator,
        collision_checker=checker,
        collision_check_step=v.get_collision_check_step(environment),
        goal_position_tolerance=v.GOAL_POSITION_TOLERANCE,
        goal_orientation_tolerance=v.GOAL_ORIENTATION_TOLERANCE,
        max_iterations=v.MAX_ITERATIONS,
        rotation_cost_radius=0.5,
        sequence_validator=sequence_validator,
        steering_transition_time=v.STEERING_TRANSITION_TIME,
        enable_steering_validation=True,
        motion_cost_factors=v.MOTION_COST_FACTORS,
    )

    return planner, build_s


def run_case(environment, generator, sequence_validator, checker, start, goal):

    times, build_times = [], []
    path = planner = None

    for _ in range(REPEATS):

        planner, build_s = build_planner(
            environment, generator, sequence_validator, checker
        )

        t0 = time.perf_counter()
        path = planner.search(start, goal)
        search_s = time.perf_counter() - t0

        build_times.append(build_s)
        times.append(search_s)

    return path, planner, statistics.median(build_times), statistics.median(times)


# ============================================================
# MAIN
# ============================================================

def main():

    parser = argparse.ArgumentParser()
    parser.add_argument("--senior-paths", default=str(DEFAULT_SENIOR_RESULTS))
    parser.add_argument("--out", default=str(ROOT / "experiments" / "hasil_local_replan"))
    parser.add_argument(
        "--obstacle-margin", type=float, default=0.0,
        help="jarak aman tambahan (m) di sekeliling obstacle; obstacle di grid "
             "diperbesar sebesar ini. Kakak tingkat memakai safety_margin 1.0 m.")
    args = parser.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    campus = v.create_environment()
    environment = campus.environment
    clean_grid = environment.grid.copy()

    checker = CollisionChecker(
        environment=environment,
        vehicle_length=v.VEHICLE_LENGTH,
        vehicle_width=v.VEHICLE_WIDTH,
        safety_margin=v.SAFETY_MARGIN,
    )

    sequence_validator = v.create_sequence_validator(v.create_vehicle_model())

    generators = {
        name: MotionPrimitiveGenerator(
            speed=v.PRIMITIVE_SPEED,
            duration=v.PRIMITIVE_DURATION,
            rotation_rate=v.PRIMITIVE_ROTATION_RATE,
            diagonal_angles=angles,
        )
        for name, angles in VARIANTS.items()
    }

    rows = []
    plots = {}

    print(f"\nKendaraan: {config.SIM_VEHICLE_LENGTH} x {config.SIM_VEHICLE_WIDTH} m, "
          f"safety margin {v.SAFETY_MARGIN} m, obstacle r = {OBSTACLE_RADIUS} m "
          f"+ margin obstacle {args.obstacle_margin} m")

    for scen, info in SCENARIOS.items():

        pts, s = load_polyline(Path(args.senior_paths) / f"{scen}_global.csv")
        ox, oy = info["obstacle"]
        s_obs, d_obs = closest_arc_length(pts, s, np.array([ox, oy]))

        print(f"\n=== {scen}: obstacle {ox, oy}, jarak ke lintasan global {d_obs:.2f} m, "
              f"s_obs = {s_obs:.1f} m dari {s[-1]:.1f} m")

        for D in DETECTION_DISTANCES:

            sx, sy, sth = point_at(pts, s, s_obs - D)
            gx, gy, gth_tangent = point_at(pts, s, s_obs + REJOIN_AFTER)
            heading_diff = math.degrees(
                abs((gth_tangent - sth + math.pi) % (2 * math.pi) - math.pi)
            )

            start = VehicleState(x=sx, y=sy, theta=sth,
                                 steering_angles=v.INITIAL_STEERING)
            goal = VehicleState(x=gx, y=gy, theta=sth)

            cases = [("A_diagonal30", True), ("B_no_diagonal", True),
                     ("A_diagonal30", False)]

            for variant, with_obstacle in cases:

                environment.grid[:, :] = clean_grid
                if with_obstacle:
                    stamp_disk(environment, ox, oy,
                               OBSTACLE_RADIUS + args.obstacle_margin)

                generator = generators[variant]

                if checker.is_pose_collision(sx, sy, sth):
                    status = "start_collision"
                    path, planner, build_s, search_s = None, None, 0.0, 0.0
                else:
                    path, planner, build_s, search_s = run_case(
                        environment, generator, sequence_validator,
                        checker, start, goal,
                    )
                    status = "found" if path is not None else "not_found"

                row = {
                    "skenario": scen,
                    "jarak_deteksi_m": D,
                    "varian": variant if with_obstacle else variant + "_tanpa_obstacle",
                    "status": status,
                    "waktu_heuristik_s": round(build_s, 3),
                    "waktu_search_s": round(search_s, 3),
                    "waktu_total_s": round(build_s + search_s, 3),
                    "masuk_anggaran_0p5s": (build_s + search_s) <= TIME_BUDGET_S,
                    "sisa_anggaran_pso_s": round(TIME_BUDGET_S - build_s - search_s, 3),
                    "iterasi": planner.iterations if planner else "",
                    "tolak_tabrakan": planner.collision_rejections if planner else "",
                    "selisih_heading_jalan_deg": round(heading_diff, 1),
                    "panjang_m": "",
                    "clearance_min_m": "",
                    "ganti_steering": "",
                    "estimasi_eksekusi_s": "",
                    "primitive": "",
                }

                if path is not None:
                    prims = [n.primitive for n in path[1:] if n.primitive]
                    samples = path_samples(path, generator)
                    length = sum(
                        math.hypot(b.state.x - a.state.x, b.state.y - a.state.y)
                        for a, b in zip(path, path[1:])
                    )
                    clearance = min(
                        point_polygon_distance(
                            ox, oy,
                            body_polygon(st.x, st.y, st.theta,
                                         config.SIM_VEHICLE_LENGTH,
                                         config.SIM_VEHICLE_WIDTH),
                        )
                        for st in samples
                    ) - OBSTACLE_RADIUS
                    changes = sum(
                        1 for a, b in zip(prims, prims[1:])
                        if steering_group(a) != steering_group(b)
                    )
                    counts = {}
                    for p in prims:
                        counts[p.name] = counts.get(p.name, 0) + 1
                    row.update(
                        panjang_m=round(length, 2),
                        clearance_min_m=round(clearance, 2),
                        ganti_steering=changes,
                        estimasi_eksekusi_s=round(
                            sum(p.duration for p in prims)
                            + v.STEERING_TRANSITION_TIME * changes, 1),
                        primitive=" ".join(f"{k}:{c}" for k, c in sorted(counts.items())),
                    )

                    if with_obstacle and D == DETECTION_DISTANCES[0]:
                        plots[(scen, variant)] = (
                            pts, (ox, oy), samples, start, goal
                        )

                rows.append(row)

                print(
                    f"  D={D:>4.0f} m  {row['varian']:<30} {status:<10} "
                    f"total {row['waktu_total_s']:>6.3f} s "
                    f"(heur {row['waktu_heuristik_s']:.3f} + search {row['waktu_search_s']:.3f})  "
                    f"iter {row['iterasi']!s:>5}  clr {row['clearance_min_m']!s:>5} m  "
                    f"{row['primitive']}"
                )

    environment.grid[:, :] = clean_grid

    csv_path = out_dir / "local_replan_timing.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    plot_cases(environment, clean_grid, plots, out_dir)

    print(f"\nCSV  : {csv_path}")
    print(f"Plot : {out_dir}")


def plot_cases(environment, clean_grid, plots, out_dir):

    for scen in SCENARIOS:

        cases = {k[1]: val for k, val in plots.items() if k[0] == scen}
        if not cases:
            continue

        fig, axes = plt.subplots(1, len(cases), figsize=(6 * len(cases), 6),
                                 squeeze=False)

        for ax, (variant, (pts, (ox, oy), samples, start, goal)) in zip(
                axes[0], sorted(cases.items())):

            xs = [st.x for st in samples]
            ys = [st.y for st in samples]
            pad = 12.0
            x0, x1 = min(xs + [ox]) - pad, max(xs + [ox]) + pad
            y0, y1 = min(ys + [oy]) - pad, max(ys + [oy]) + pad

            # Gambar hanya potongan peta di sekitar lintasan (hemat memori;
            # seluruh peta 1697 x 2343 sel bisa kehabisan RAM saat render).
            res = environment.resolution
            c0, r0 = environment.world_to_grid(x0, y0)
            c1, r1 = environment.world_to_grid(x1, y1)
            c0, c1 = max(0, c0), min(environment.width, c1 + 1)
            r0, r1 = max(0, r0), min(environment.height, r1 + 1)
            crop = (clean_grid[r0:r1, c0:c1] != 0).astype(np.uint8)
            ext = [environment.origin_x + c0 * res, environment.origin_x + c1 * res,
                   environment.origin_y + r0 * res, environment.origin_y + r1 * res]
            ax.imshow(crop, cmap="Greys", origin="lower", extent=ext,
                      vmin=0, vmax=1.6, interpolation="nearest")
            ax.plot(pts[:, 0], pts[:, 1], "--", color="#2a78d6", lw=1.2,
                    label="lintasan global (kakak tingkat)")
            ax.add_patch(plt.Circle((ox, oy), OBSTACLE_RADIUS, color="#d63a2a",
                                    alpha=0.8, label="obstacle r=2 m"))
            for st in samples[::4]:
                poly = body_polygon(st.x, st.y, st.theta,
                                    config.SIM_VEHICLE_LENGTH, config.SIM_VEHICLE_WIDTH)
                ax.add_patch(plt.Polygon(poly, fill=False, ec="#1baf7a", lw=0.6))
            ax.plot(xs, ys, color="#1baf7a", lw=1.6, label="Hybrid A* lokal")
            ax.plot(start.x, start.y, "o", color="black", label="start (deteksi 30 m)")
            ax.plot(goal.x, goal.y, "s", color="black", label="rejoin")
            ax.set_xlim(x0, x1)
            ax.set_ylim(y0, y1)
            ax.set_aspect("equal")
            ax.set_title(f"{scen} - {variant}")
            ax.legend(loc="best", fontsize=7)

        fig.tight_layout()
        fig.savefig(out_dir / f"{scen}_local_replan.png", dpi=150)
        plt.close(fig)


if __name__ == "__main__":
    main()
