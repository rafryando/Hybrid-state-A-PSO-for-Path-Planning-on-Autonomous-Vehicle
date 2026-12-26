"""Ukur t_rep (R1-R6) pada skenario L1 sederhana: jalan lurus 12 m, satu rintangan memotong jalur.

    python -m scripts.run_replan --strategy RP2 --n 10 --seed 0
Waktu nyata (time.perf_counter), t_bud dari konfigurasi. Keluaran CSV di out/replan/.
"""
import argparse
import csv
import time
from pathlib import Path

import numpy as np

from hapso.env.grid_map import GridMap
from hapso.params import load_params
from hapso.planner import plan
from hapso.replan.local import LocalReplanner
from hapso.replan.sim import VehicleSim, place_for_dhit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--strategy", choices=["RP0", "RP1", "RP2"], default="RP2")
    ap.add_argument("--n", type=int, default=10, help="jumlah instans per d_hit")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--budget", type=float, default=None, help="ganti t_bud (s) untuk eksplorasi")
    ap.add_argument("--out", default="out/replan")
    ap.add_argument("--config", default=None, help="final (default, metode yang dievaluasi), tuned (default lama), atau rev14 (angka naskah)")
    a = ap.parse_args()
    if a.config:
        import os
        os.environ["HAPSO_PLANNER"] = a.config
    P = load_params()
    g = np.ones((70, 400), np.int8)
    g[5:65, 5:395] = 0
    gm0 = GridMap(g, 0.2, (0.0, 0.0))
    goal = (72.0, 7.0, 0.0)
    path = plan(P, gm0, (5.0, 7.0, 0.0), goal, method="B0").path
    rng = np.random.default_rng(a.seed)
    rows = []
    for d_hit in (5.0, 10.0, 15.0):
        for i in range(a.n):
            lat, rad = rng.uniform(-1.5, 1.5), rng.uniform(0.3, 1.0)
            gm = gm0.copy()
            gm.edt()
            ob, s_c, _ = place_for_dhit(P, gm, path, 40.0, lat, rad, d_hit)
            if s_c is None:
                continue
            sim = VehicleSim(P, path)
            sim.s = s_c
            lr = LocalReplanner(P, gm, path, goal, a.strategy, seed=a.seed + i, budget=a.budget)
            t0 = time.perf_counter()
            out = lr.on_obstacles([ob], sim.pose_fn(time.perf_counter, t0))
            rows.append({"d_hit": d_hit, "i": i, "lateral": round(lat, 2), "radius": round(rad, 2),
                         "status": out.status, "action": out.action, "t_rep": round(out.t_rep, 4),
                         "pso": out.used_pso, "attempts": out.attempts})
            print(rows[-1], flush=True)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    with open(Path(a.out) / f"trep_{a.strategy}_s{a.seed}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    t = np.array([r["t_rep"] for r in rows])
    print(f"t_rep median {np.median(t):.3f} s, p95 {np.percentile(t, 95):.3f} s, maks {t.max():.3f} s; "
          f"OK {sum(r['status'] == 'OK' for r in rows)}/{len(rows)}")


if __name__ == "__main__":
    main()
