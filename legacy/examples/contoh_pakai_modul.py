"""
Contoh paling sederhana memakai modul path planning.

Jalankan dari folder root proyek:
    python examples\contoh_pakai_modul.py

Ubah START_ID / GOAL_ID untuk rute lain (jarak pendek dulu, < ~80 m).
"""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning_module import PathPlanningModule, VehiclePose, GoalRequest, ObstacleReport

planner = PathPlanningModule()

# ---- INPUT: ubah sesuai kebutuhan ----
START_ID, GOAL_ID = 23, 45          # checkpoint kampus (0-54); jarak pendek dulu (< ~80 m)
# --------------------------------------

start = planner.campus.get_checkpoint(START_ID)
goal = planner.campus.get_checkpoint(GOAL_ID)

# Heading mobil = arah dari start ke goal (di mobil nyata: dari IMU).
heading = math.atan2(goal.y - start.y, goal.x - start.x)
pose = VehiclePose(x=start.x, y=start.y, heading=heading)

# 1. Rute global
route = planner.plan_global(pose, GoalRequest(checkpoint_id=GOAL_ID, heading=heading))
print("GLOBAL :", route.status, f"{route.compute_time_s:.2f} s,", len(route.waypoints), "waypoint")
for w in route.waypoints[:5]:
    print(f"   x={w.x:9.2f}  y={w.y:9.2f}  heading={math.degrees(w.heading):7.1f} deg")

# 2. Vision: obstakel tepat di rute, 15 m di depan mobil (posisi RELATIF mobil)
if route.ok:
    pose_now = VehiclePose(x=route.waypoints[3].x, y=route.waypoints[3].y,
                           heading=route.waypoints[3].heading)
    target = route.waypoints[18]
    dx, dy = target.x - pose_now.x, target.y - pose_now.y
    c, s = math.cos(pose_now.heading), math.sin(pose_now.heading)
    obstacle = ObstacleReport(x_rel=c * dx + s * dy, y_rel=-s * dx + c * dy, radius=1.0)
    print(f"VISION : obstakel x_rel={obstacle.x_rel:.1f} m, y_rel={obstacle.y_rel:.1f} m, r=1.0 m")

    new_route = planner.replan(pose_now, [obstacle])
    print("REPLAN :", new_route.status, f"{new_route.compute_time_s:.2f} s |", new_route.message)

    # Output untuk modul kendali (JSON):
    (ROOT / "examples" / "route_replan.json").write_text(new_route.to_json(), encoding="utf-8")
    print("JSON ditulis ke", (ROOT / "examples" / "route_replan.json").resolve())
