"""
Demo lengkap modul path planning AEV (alur tim: integrasi -> path planning
-> vision -> replan), dengan fitur visualisasi seperti
visualize_hybrid_astar_trajectory.py.

Alur:
    1. Pilih start & goal (checkpoint kampus) -> plan_global().
    2. Trajektori berwaktu rute global dibangun & divalidasi
       (TrajectoryBuilder + TrajectoryValidator).
    3. "Vision" melaporkan obstakel di depan mobil (posisi RELATIF mobil)
       -> replan() (lokal dulu, lalu global bila perlu).
    4. Trajektori rute replan dibangun & divalidasi.
    5. Gambar: peta + checkpoint + rute global + trajektori replan
       (warna = waktu) + footprint + obstakel; zoom area obstakel dengan
       bodi golf cart & heading; profil gerak (vx, vy, yaw rate).
    6. Semua pesan antarmodul disimpan sebagai JSON + PNG.

Jalankan dari folder root proyek:

    python examples/demo_path_planning_module.py
        Mode interaktif: pilih checkpoint, pilih pakai PSO atau tidak,
        isi posisi obstakel.

    python examples/demo_path_planning_module.py --start 23 --goal 45 --obstakel 20,0,1.0
        Tanpa interaksi. --obstakel = jarak sepanjang rute dari start (m),
        offset lateral (m, + = kiri rute), radius (m).

    python examples/demo_path_planning_module.py --segmen-s2
        Preset ruas jalan S2 kakak tingkat (110 m, obstakel r = 2 m).

Opsi lain: --deteksi D (jarak mobil ke obstakel saat terdeteksi, m),
--margin M (jarak aman obstakel, m), --no-show (tanpa jendela gambar),
--out FOLDER (lokasi output), --pso / --tanpa-pso (tanpa interaksi;
default dengan PSO). Output tanpa PSO disimpan ke folder berakhiran
_tanpa_pso supaya bisa dibandingkan dengan hasil PSO.
"""

import argparse
import json
import math
import os
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.chdir(ROOT)

NO_SHOW = "--no-show" in sys.argv

import matplotlib                                  # noqa: E402
if NO_SHOW:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt                    # noqa: E402
import numpy as np                                 # noqa: E402

import config                                      # noqa: E402
import visualize_hybrid_astar_trajectory as v      # noqa: E402
from planning_module import (                      # noqa: E402
    GoalRequest,
    ObstacleReport,
    PathPlanningModule,
    VehiclePose,
)
from planning_module.global_route import (         # noqa: E402
    arc_lengths as polyline_arc_lengths,
    coarse_grid_path,
    feasible_goal,
    point_and_direction,
)

S2_OBSTACLE = (-312.8, 468.1)
S2_SEGMENT_LENGTH = 110.0
S2_RADIUS = 2.0
S2_DETECTION = 30.0

DEFAULT_RADIUS = 1.0
DEFAULT_MARGIN = 1.0
LONG_ROUTE_INFO_M = 80.0


# ============================================================
# ARGUMEN & INPUT
# ============================================================

def parse_args():

    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--segmen-s2", action="store_true")
    p.add_argument("--start", type=int)
    p.add_argument("--goal", type=int)
    p.add_argument("--obstakel", help="s,lateral,radius (m)")
    p.add_argument("--deteksi", type=float, help="jarak deteksi (m)")
    p.add_argument("--margin", type=float, default=DEFAULT_MARGIN)
    p.add_argument("--no-show", action="store_true")
    p.add_argument("--out", help="folder output (default examples/hasil_demo_<rute>)")
    pso = p.add_mutually_exclusive_group()
    pso.add_argument("--pso", dest="pso", action="store_true", default=None,
                     help="haluskan rute dengan PSO (default tanpa interaksi)")
    pso.add_argument("--tanpa-pso", dest="pso", action="store_false",
                     help="pakai rute Hybrid A* saja, tanpa PSO")
    args = p.parse_args()

    if (args.start is None) != (args.goal is None):
        p.error("--start dan --goal harus diisi bersama.")

    return args


def ask_yes_no(prompt, default=True):
    """Pertanyaan y/n; Enter = default."""

    hint = "Y/n" if default else "y/N"

    while True:

        text = input(f"{prompt} [{hint}]: ").strip().lower()

        if not text:
            return default
        if text in ("y", "ya", "yes"):
            return True
        if text in ("n", "tidak", "no"):
            return False

        print("  [ERROR] Ketik y atau n.")


def ask_float(prompt, default, low, high):
    """Input angka dengan nilai default; 'q' = batal (return None)."""

    while True:

        text = input(f"{prompt} [{default:g}]: ").strip()

        if text.lower() in ("q", "quit", "exit"):
            return None

        if not text:
            return default

        try:
            value = float(text.replace(",", "."))
        except ValueError:
            print("  [ERROR] Masukkan angka.")
            continue

        if not low <= value <= high:
            print(f"  [ERROR] Nilai harus antara {low:g} dan {high:g}.")
            continue

        return value


# ============================================================
# GEOMETRI RUTE
# ============================================================

def arc_lengths(waypoints):

    s = [0.0]
    for a, b in zip(waypoints, waypoints[1:]):
        s.append(s[-1] + math.hypot(b.x - a.x, b.y - a.y))
    return s


def travel_direction(waypoints, i):
    """Arah GERAK di waypoint i (bisa beda dari heading bodi saat diagonal)."""

    for a, b in ((i, i + 1), (i - 1, i)):
        if 0 <= a and b < len(waypoints):
            dx = waypoints[b].x - waypoints[a].x
            dy = waypoints[b].y - waypoints[a].y
            if math.hypot(dx, dy) > 1e-6:
                return math.atan2(dy, dx)

    return waypoints[i].heading


def to_relative(pose, x, y):

    dx, dy = x - pose.x, y - pose.y
    c, s = math.cos(pose.heading), math.sin(pose.heading)
    return c * dx + s * dy, -s * dx + c * dy


def make_obstacle(waypoints, s_obs, lateral, radius, detection):
    """
    Obstakel di rute pada jarak s_obs dari start (geser lateral ke kiri
    arah gerak), dilihat dari waypoint 'detection' m sebelumnya.
    Return (pose_saat_deteksi, ObstacleReport, (x, y) obstakel di peta).
    """

    s = arc_lengths(waypoints)
    k = min(int(np.searchsorted(s, s_obs)), len(waypoints) - 1)
    direction = travel_direction(waypoints, k)

    ox = waypoints[k].x - math.sin(direction) * lateral
    oy = waypoints[k].y + math.cos(direction) * lateral

    i_pose = max(int(np.searchsorted(s, s[k] - detection)), 0)
    p = waypoints[i_pose]
    pose = VehiclePose(x=p.x, y=p.y, heading=p.heading)

    x_rel, y_rel = to_relative(pose, ox, oy)

    report = ObstacleReport(
        x_rel=x_rel, y_rel=y_rel, radius=radius,
        distance=math.hypot(x_rel, y_rel), obstacle_id="vision-1",
    )

    return pose, report, (ox, oy)


# ============================================================
# SKENARIO
# ============================================================

def scenario_s2():

    sys.path.insert(0, str(ROOT / "experiments"))
    import local_replan_timing as E

    pts, s = E.load_polyline(E.DEFAULT_SENIOR_RESULTS / "S2_global.csv")
    sx, sy, sth = E.point_at(pts, s, 0.0)
    gx, gy, _ = E.point_at(pts, s, S2_SEGMENT_LENGTH)

    return dict(
        label="segmen_s2",
        title=f"Ruas S2 kakak tingkat ({S2_SEGMENT_LENGTH:.0f} m)",
        start=VehiclePose(x=sx, y=sy, heading=sth),
        goal=GoalRequest(x=gx, y=gy, heading=sth),
        start_id="S2-awal",
        goal_id="S2-akhir",
    )


def start_pose_at_checkpoint(module, a, b):
    """
    Pose start di checkpoint a. Di mobil nyata pose datang dari GPS/IMU;
    di demo heading = arah jalan di start (dari rute kasar grid), dan bila
    koordinat checkpoint tidak muat untuk footprint (terlalu dekat tepi
    jalan) start digeser ke posisi layak terdekat sepanjang rute.
    """

    coarse = coarse_grid_path(
        module.environment,
        min(module.checker.half_length, module.checker.half_width),
        (a.x, a.y), (b.x, b.y),
    )

    if coarse is None:
        return VehiclePose(x=a.x, y=a.y, heading=math.atan2(b.y - a.y, b.x - a.x))

    s = polyline_arc_lengths(coarse)
    _, _, heading = point_and_direction(coarse, s, min(2.5, s[-1]))

    # feasible_goal mencari dari ujung polyline; balik supaya ujungnya start.
    placed = feasible_goal(coarse[::-1], module.checker, heading)

    if placed is None:
        return VehiclePose(x=a.x, y=a.y, heading=heading)

    x, y, shift = placed
    if shift > 1e-6:
        print(f"    [INFO] Koordinat CP {a.id} tidak muat untuk footprint; "
              f"start digeser {shift:.1f} m ke posisi layak.")

    return VehiclePose(x=x, y=y, heading=heading)


def scenario_checkpoints(module, start_id, goal_id):

    campus = module.campus
    a = campus.get_checkpoint(start_id)
    b = campus.get_checkpoint(goal_id)

    return dict(
        label=f"{start_id}_{goal_id}",
        title=f"CP {start_id} ({a.description}) -> CP {goal_id} ({b.description})",
        start=start_pose_at_checkpoint(module, a, b),
        # Heading goal dipilih modul dari arah jalan di goal.
        goal=GoalRequest(checkpoint_id=goal_id),
        start_id=start_id,
        goal_id=goal_id,
        distance=math.hypot(b.x - a.x, b.y - a.y),
    )


def scenario_interactive(module):

    campus = module.campus
    route = v.select_campus_route(campus, v.create_checkpoint_validator(campus))

    if route is None:
        return None

    if route.euclidean_distance > LONG_ROUTE_INFO_M:
        print(f"\n[INFO] Jarak lurus {route.euclidean_distance:.0f} m: rute dibagi "
              "per segmen +-40 m; untuk 500-700 m perkirakan +-10-20 s.")

    return scenario_checkpoints(module, route.start_id, route.goal_id)


# ============================================================
# TRAJEKTORI
# ============================================================

def build_and_validate(module, vehicle_model, nodes, title):

    stats = types.SimpleNamespace(
        get_statistics=lambda s=dict(module.last_statistics): s
    )

    print(f"\n[{title}] Membangun trajektori berwaktu Hybrid A*...")
    trajectory = v.build_trajectory(list(nodes), module.generator,
                                    module.sequence_validator)

    pso_trajectory, pso_validation = module.active_trajectory()

    if pso_trajectory is None:
        print(f"[{title}] Memvalidasi trajektori ({trajectory.sample_count} sampel)...")
        validation = v.validate_trajectory(trajectory, vehicle_model,
                                           module.validation_checker, module.environment)
        v.print_results(list(nodes), trajectory, stats, validation)
        return trajectory, validation

    pso = module.last_pso
    print(f"[{title}] PSO standar: {pso.evaluations} evaluasi, {pso.pso_time_s:.2f} s, "
          f"biaya {pso.cost_reference:.1f} -> {pso.cost_optimized:.1f}")
    v.print_results(list(nodes), pso_trajectory, stats, pso_validation)

    def length(points):
        return sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(points, points[1:]))

    print(f"\n[{title}] PERBANDINGAN          Hybrid A*      PSO")
    print(f"    panjang lintasan (m)   {length(trajectory.points):9.1f} {length(pso_trajectory.points):9.1f}")
    print(f"    durasi total (s)       {trajectory.duration:9.1f} {pso_trajectory.duration:9.1f}")
    print(f"    transisi roda (s)      {trajectory.steering_transition_duration:9.1f} "
          f"{pso_trajectory.steering_transition_duration:9.1f}")
    print(f"    gerak lateral (vy!=0)  {sum(1 for p in trajectory.points if abs(p.vy) > 1e-9):9d} "
          f"{sum(1 for p in pso_trajectory.points if abs(p.vy) > 1e-9):9d}  (sampel)")

    return pso_trajectory, pso_validation


# ============================================================
# OUTPUT
# ============================================================

def write_json(out, name, message):

    (out / name).write_text(
        json.dumps(message.to_dict(), indent=2, ensure_ascii=False),
        encoding="utf-8",
    )


def map_proxy(environment, x0, x1, y0, y1):
    """Potongan peta berbentuk 'campus_data' untuk v.plot_environment
    (menghemat memori dibanding menggambar seluruh peta)."""

    res = environment.resolution
    c0, r0 = environment.world_to_grid(x0, y0)
    c1, r1 = environment.world_to_grid(x1, y1)
    c0, r0 = max(c0, 0), max(r0, 0)
    c1 = min(c1 + 1, environment.width)
    r1 = min(r1 + 1, environment.height)

    grid = environment.get_grid()[r0:r1, c0:c1].copy()

    env = types.SimpleNamespace(
        get_grid=lambda: grid,
        origin_x=environment.origin_x + c0 * res,
        origin_y=environment.origin_y + r0 * res,
        width=c1 - c0,
        height=r1 - r0,
        resolution=res,
    )

    return types.SimpleNamespace(environment=env)


def draw_obstacle(ax, obstacle_xy, radius, margin):

    ox, oy = obstacle_xy
    ax.add_patch(plt.Circle((ox, oy), radius + margin, fill=False, ls=":",
                            ec="#d63a2a", lw=1.2, zorder=6,
                            label="zona aman (r + margin)"))
    ax.add_patch(plt.Circle((ox, oy), radius, color="#d63a2a", alpha=0.85,
                            zorder=6, label=f"obstakel r = {radius:g} m"))


def draw_bodies(ax, waypoints, x0, x1, y0, y1, every=3):

    hl = config.SIM_VEHICLE_LENGTH / 2.0
    hw = config.SIM_VEHICLE_WIDTH / 2.0
    shown = [w for w in waypoints[::every] if x0 <= w.x <= x1 and y0 <= w.y <= y1]

    for i, w in enumerate(shown):
        c, s = math.cos(w.heading), math.sin(w.heading)
        body = [(w.x + c * a - s * b, w.y + s * a + c * b)
                for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]
        ax.add_patch(plt.Polygon(body, fill=False, ec="#0f7a55", lw=0.8, zorder=5,
                                 label="bodi golf cart" if i == 0 else None))

    if shown:
        ax.quiver([w.x for w in shown], [w.y for w in shown],
                  [math.cos(w.heading) for w in shown],
                  [math.sin(w.heading) for w in shown],
                  color="#0f7a55", scale=28, width=0.004, zorder=5,
                  label="heading bodi")


def plot_all(module, campus, scenario, route, replan, traj_global, traj_replan,
             obstacle_xy, radius, margin, pose, out, raw=None):
    """raw: {'global': [(x, y)], 'replan': [(x, y)]} jalur Hybrid A* sebelum PSO."""

    raw = raw or {}
    env = module.environment
    module.clear_obstacles()                        # gambar peta bersih

    gw = route.waypoints
    rw = replan.waypoints if replan is not None and replan.ok else ()
    traj = traj_replan if traj_replan is not None else traj_global

    xs = [w.x for w in gw + tuple(rw)] + ([obstacle_xy[0]] if obstacle_xy else [])
    ys = [w.y for w in gw + tuple(rw)] + ([obstacle_xy[1]] if obstacle_xy else [])
    pad = 30.0
    x0, x1, y0, y1 = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad

    # Legenda diletakkan di LUAR area plot (di bawah tiap panel) supaya
    # tidak menutupi peta, rute, dan obstakel.
    fig = plt.figure(figsize=(16, 13), constrained_layout=True)
    gs = fig.add_gridspec(2, 2, height_ratios=[3.2, 1.3], width_ratios=[1.25, 1])
    ax_map = fig.add_subplot(gs[0, 0])
    ax_zoom = fig.add_subplot(gs[0, 1])
    ax_prof = fig.add_subplot(gs[1, :])

    # ---------------- Peta rute ----------------
    v.plot_environment(ax_map, map_proxy(env, x0, x1, y0, y1))
    v.plot_campus_checkpoints(ax_map, campus)
    if raw.get("global"):
        ax_map.plot(*zip(*raw["global"]), ":", color="0.55", lw=1.1, zorder=3,
                    label="Hybrid A* global (sebelum PSO)")
    ax_map.plot([w.x for w in gw], [w.y for w in gw], "--", color="#2a78d6",
                lw=1.4, zorder=3, label=f"rute global terbit (#{route.route_id})")
    v.plot_time_trajectory(ax_map, traj)
    v.plot_vehicle_footprints(ax_map, traj, module.checker)

    start = types.SimpleNamespace(x=gw[0].x, y=gw[0].y, theta=gw[0].heading)
    goal = types.SimpleNamespace(x=gw[-1].x, y=gw[-1].y, theta=gw[-1].heading)
    v.plot_start_goal(ax_map, start, goal,
                      types.SimpleNamespace(id=scenario["start_id"]),
                      types.SimpleNamespace(id=scenario["goal_id"]))

    if obstacle_xy:
        draw_obstacle(ax_map, obstacle_xy, radius, margin)
        ax_map.plot(pose.x, pose.y, "D", color="black", ms=6, zorder=8,
                    label="pose saat deteksi")

    ax_map.set_title(f"Rute: {scenario['title']}", fontsize=10)
    ax_map.legend(loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=3,
                  fontsize=7.5, frameon=False)

    # ---------------- Zoom obstakel ----------------
    if obstacle_xy:
        zx, zy, zp = obstacle_xy[0], obstacle_xy[1], 25.0
    else:
        zx, zy, zp = gw[len(gw) // 2].x, gw[len(gw) // 2].y, 25.0
    zx0, zx1, zy0, zy1 = zx - zp, zx + zp, zy - zp, zy + zp

    v.plot_environment(ax_zoom, map_proxy(env, zx0, zx1, zy0, zy1))
    ax_zoom.plot([w.x for w in gw], [w.y for w in gw], "--", color="#2a78d6",
                 lw=1.2, label="rute global")
    if raw.get("replan"):
        ax_zoom.plot(*zip(*raw["replan"]), ":", color="0.45", lw=1.3,
                     label="Hybrid A* replan (sebelum PSO)")
    if rw:
        ax_zoom.plot([w.x for w in rw], [w.y for w in rw], color="#1baf7a",
                     lw=1.8, label="rute replan")
        draw_bodies(ax_zoom, rw, zx0, zx1, zy0, zy1)
    if obstacle_xy:
        draw_obstacle(ax_zoom, obstacle_xy, radius, margin)
        ax_zoom.plot(pose.x, pose.y, "D", color="black", ms=6, zorder=8,
                     label="pose saat deteksi")
    ax_zoom.set_xlim(zx0, zx1)
    ax_zoom.set_ylim(zy0, zy1)
    status = (f"{replan.status} ({replan.compute_time_s:.2f} s)"
              if replan is not None else "tidak dijalankan")
    ax_zoom.set_title(f"Zoom area obstakel - replan: {status}", fontsize=10)
    ax_zoom.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=2,
                   fontsize=7.5, frameon=False)

    # ---------------- Profil gerak ----------------
    v.plot_motion_profiles(ax_prof, traj)
    ax_prof.set_title("Profil gerak trajektori " +
                      ("replan" if traj_replan is not None else "global"))

    # plot_motion_profiles menaruh legenda di dalam grafik (kanan atas);
    # pindahkan ke bawah sumbu waktu.
    legend = ax_prof.get_legend()
    if legend is not None:
        handles = legend.legend_handles
        labels = [text.get_text() for text in legend.get_texts()]
        legend.remove()
        ax_prof.legend(handles, labels, loc="upper center",
                       bbox_to_anchor=(0.5, -0.2), ncol=len(labels),
                       fontsize=8, frameon=False)

    fig.suptitle(f"Modul Path Planning AEV - {scenario.get('mode', 'Hybrid A*')} (4WIS): "
                 "rute global, obstakel vision, dan replan",
                 fontsize=13, fontweight="bold")

    png = out / "demo_route.png"
    fig.savefig(png, dpi=150)
    print(f"\nGambar disimpan: {png}")

    if not NO_SHOW:
        plt.show()

    plt.close(fig)


# ============================================================
# MAIN
# ============================================================

def main():

    args = parse_args()

    print("=" * 72)
    print("DEMO MODUL PATH PLANNING AEV (golf cart 4WIS "
          f"{config.SIM_VEHICLE_LENGTH} x {config.SIM_VEHICLE_WIDTH} m)")
    print("=" * 72)

    print("\n[1] Memuat peta, checkpoint, dan modul path planning...")
    module = PathPlanningModule(obstacle_margin=args.margin)
    campus = module.campus
    vehicle_model = v.create_vehicle_model()

    # ---------------- Skenario ----------------
    if args.segmen_s2:
        scenario = scenario_s2()
    elif args.start is not None:
        scenario = scenario_checkpoints(module, args.start, args.goal)
    else:
        print("\n[2] Pilih rute (mode interaktif)")
        scenario = scenario_interactive(module)
        if scenario is None:
            print("Demo dibatalkan.")
            return

    # ---------------- PSO ya/tidak ----------------
    interactive = not args.segmen_s2 and args.start is None
    use_pso = args.pso

    if use_pso is None:
        if interactive:
            print("\n[PSO] PSO menghaluskan jalur Hybrid A* (tanpa zig-zag/gerak diagonal),")
            print("      menambah waktu komputasi +-2 s per 100 m rute.")
            use_pso = ask_yes_no("Gunakan PSO untuk menghaluskan rute?", True)
        else:
            use_pso = True

    if not use_pso:
        module.smoother = None

    print(f"\n    Mode perencanaan: {'Hybrid A* + PSO' if use_pso else 'Hybrid A* saja (tanpa PSO)'}")

    label = scenario["label"] + ("" if use_pso else "_tanpa_pso")
    scenario["mode"] = "Hybrid A* + PSO" if use_pso else "Hybrid A* (tanpa PSO)"

    out = (Path(args.out) if args.out
           else ROOT / "examples" / f"hasil_demo_{label}")
    out.mkdir(parents=True, exist_ok=True)

    # ---------------- Rute global ----------------
    print(f"\n[3] Rute global: {scenario['title']}")
    route = module.plan_global(scenario["start"], scenario["goal"])
    print(f"    status={route.status} waktu={route.compute_time_s:.2f} s "
          f"iterasi={module.last_statistics.get('iterations')} "
          f"waypoint={len(route.waypoints)} | {route.message}")

    write_json(out, "request_pose_start.json", scenario["start"])
    write_json(out, "request_goal.json", scenario["goal"])
    write_json(out, "route_global.json", route)

    if not route.ok:
        print("\nRute global gagal; demo berhenti. Pesan JSON tersimpan di", out)
        return

    raw = ({"global": [(n.state.x, n.state.y) for n in module.active_path()]}
           if use_pso else {})
    traj_global, _ = build_and_validate(module, vehicle_model,
                                        module.active_path(), "GLOBAL")

    # ---------------- Obstakel dari vision ----------------
    length = arc_lengths(route.waypoints)[-1]
    print(f"\n[4] Obstakel dari vision (panjang rute global {length:.1f} m)")

    if args.segmen_s2:
        radius, detection = S2_RADIUS, args.deteksi or S2_DETECTION
        s = arc_lengths(route.waypoints)
        d = [math.hypot(w.x - S2_OBSTACLE[0], w.y - S2_OBSTACLE[1])
             for w in route.waypoints]
        k = int(np.argmin(d))
        pose, report, obstacle_xy = make_obstacle(route.waypoints, s[k], 0.0,
                                                  radius, detection)
        # Pakai koordinat S2 asli (bukan proyeksi ke rute).
        obstacle_xy = S2_OBSTACLE
        x_rel, y_rel = to_relative(pose, *obstacle_xy)
        report = ObstacleReport(x_rel=x_rel, y_rel=y_rel, radius=radius,
                                distance=math.hypot(x_rel, y_rel),
                                obstacle_id="vision-S2")
    else:
        if args.obstakel:
            s_obs, lateral, radius = (float(x) for x in args.obstakel.split(","))
            detection = args.deteksi or min(20.0, max(s_obs - 2.0, 0.0))
        else:
            print("    Ketik 'q' untuk melewati replan.")
            s_obs = ask_float("    Posisi obstakel dari start sepanjang rute (m)",
                              round(0.6 * length, 1), 5.0, max(length - 5.0, 5.0))
            lateral = None if s_obs is None else ask_float(
                "    Offset lateral (m, + = kiri rute)", 0.0, -5.0, 5.0)
            radius = None if lateral is None else ask_float(
                "    Radius obstakel (m)", DEFAULT_RADIUS, 0.2, 5.0)
            detection = None if radius is None else ask_float(
                "    Jarak mobil ke obstakel saat terdeteksi (m)",
                round(min(20.0, max(s_obs - 2.0, 0.0)), 1), 0.0, s_obs)
            if detection is None:
                plot_all(module, campus, scenario, route, None, traj_global, None,
                         None, 0.0, args.margin, None, out, raw=raw)
                return

        pose, report, obstacle_xy = make_obstacle(route.waypoints, s_obs, lateral,
                                                  radius, detection)

    print(f"    obstakel relatif mobil: x={report.x_rel:.2f} m, y={report.y_rel:.2f} m, "
          f"r={report.effective_radius:g} m, jarak={report.distance:.2f} m")

    write_json(out, "request_pose_replan.json", pose)
    write_json(out, "obstacle_report.json", report)

    # ---------------- Replan ----------------
    print("\n[5] Integrasi: HOLD -> minta replan")
    replan = module.replan(pose, [report])
    print(f"    status={replan.status} waktu={replan.compute_time_s:.3f} s "
          f"iterasi={module.last_statistics.get('iterations')} "
          f"waypoint={len(replan.waypoints)} | {replan.message}")

    write_json(out, "route_replan.json", replan)

    traj_replan = None
    if replan.ok:
        if use_pso:
            raw["replan"] = [(n.state.x, n.state.y) for n in module.active_path()]
        traj_replan, _ = build_and_validate(module, vehicle_model,
                                            module.active_path(), "REPLAN")

        ox, oy = obstacle_xy
        clear = min(math.hypot(w.x - ox, w.y - oy) for w in replan.waypoints)
        need = report.effective_radius + args.margin + config.SIM_VEHICLE_WIDTH / 2
        print(f"\n    Jarak pusat mobil terdekat ke pusat obstakel: {clear:.2f} m "
              f"(minimum r + margin + setengah lebar = {need:.2f} m)")

    # ---------------- Gambar ----------------
    print("\n[6] Membuat visualisasi...")
    plot_all(module, campus, scenario, route, replan, traj_global, traj_replan,
             obstacle_xy, report.effective_radius, args.margin, pose, out, raw=raw)

    print(f"Semua output: {out}")


if __name__ == "__main__":
    main()
