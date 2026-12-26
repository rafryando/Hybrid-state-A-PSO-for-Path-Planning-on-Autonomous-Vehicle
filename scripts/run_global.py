"""Rencanakan rute global antar checkpoint kampus (G5) pada peta 0.2 m.

Contoh:
    python -m scripts.run_global --pairs 45-23 1-4 --method P --seed 1
    python -m scripts.run_global --g5 --method B0          # 10 pasang, laporan t_global
Keluaran ke out/global/: PNG jalur + footprint, CSV statistik, JSON/CSV jalur terkirim.
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np

from hapso.env.campus import load_campus, plan_region
from hapso.params import load_params
from hapso.planner import plan

G5_PAIRS = [(0, 1), (0, 45), (45, 23), (1, 4), (23, 29), (29, 31), (45, 44), (0, 23), (1, 16), (31, 0)]


def draw(gm, res, start, goal, title, out_png, P):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from hapso.vehicle.footprint import footprint_polygons

    h, w = gm.shape
    ext = (gm.origin[0], gm.origin[0] + w * gm.resolution, gm.origin[1], gm.origin[1] + h * gm.resolution)
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(gm.grid != 0, cmap="Greys", origin="lower", extent=ext, vmin=0, vmax=1.6)
    if res.p0 is not None:
        ax.plot(res.p0.x, res.p0.y, "--", c="tab:gray", lw=1.2, label="P0 (Hybrid A*)")
    if res.g is not None:
        ax.plot(res.g.x, res.g.y, c="tab:orange", lw=1.2, label="G (PSO)")
    if res.path is not None:
        p = res.path
        for k in range(0, len(p), max(1, int(3.0 / P.ds))):
            for poly in footprint_polygons(p.x[k], p.y[k], p.theta[k], p.delta[k], P.vehicle):
                ax.fill(*poly.exterior.xy, fc="none", ec="tab:green", lw=0.5)
        ax.plot(p.x, p.y, c="tab:green", lw=2, label=f"terkirim ({res.chosen})")
        st = np.flatnonzero(p.stop)
        ax.plot(p.x[st], p.y[st], "o", c="tab:red", ms=4, label="tanda henti")
    ax.plot(*start[:2], "s", c="tab:blue", ms=8, label="awal")
    ax.plot(*goal[:2], "*", c="tab:red", ms=12, label="tujuan")
    pts = np.array([start[:2], goal[:2]] + ([] if res.path is None else list(zip(res.path.x, res.path.y))))
    pad = 10
    ax.set_xlim(pts[:, 0].min() - pad, pts[:, 0].max() + pad)
    ax.set_ylim(pts[:, 1].min() - pad, pts[:, 1].max() + pad)
    ax.set_aspect("equal")
    ax.set_title(title)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=8)
    fig.savefig(out_png, dpi=120, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pairs", nargs="*", default=[])
    ap.add_argument("--g5", action="store_true", help="10 pasang checkpoint sekitar Fakultas Teknik")
    ap.add_argument("--method", choices=["B0", "B3", "P"], default="P")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--weights", choices=["W1", "W2", "W3"], default=None)
    ap.add_argument("--margin", type=float, default=30.0, help="margin koridor peta (m)")
    ap.add_argument("--max-expansions", type=int, default=None)
    ap.add_argument("--out", default="out/global")
    ap.add_argument("--config", default=None, help="final (default, metode yang dievaluasi), tuned (default lama), atau rev14 (angka naskah)")
    a = ap.parse_args()
    if a.config:
        import os
        os.environ["HAPSO_PLANNER"] = a.config
    from hapso.params import weight_set

    P = load_params()
    weights = weight_set(a.weights) if a.weights else None
    full, cps, _ = load_campus()
    pairs = G5_PAIRS if a.g5 or not a.pairs else [tuple(map(int, s.split("-"))) for s in a.pairs]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for i, j in pairs:
        A, B = cps[i], cps[j]
        gm, ep, region = plan_region(full, P, (A.x, A.y), (B.x, B.y), a.margin)
        if ep is None:
            print(f"{i}->{j}: tidak ada pose layak / checkpoint tidak terhubung ({region})")
            continue
        if region == "rute":
            print(f"{i}->{j}: koridor lurus tidak terhubung, peta dipotong di sepanjang rute jalan {gm.shape}")
        s, g, hh = ep
        res = plan(P, gm, s, g, method=a.method, seed=a.seed, weights=weights, heuristic=hh,
                   max_expansions=a.max_expansions)
        name = f"{i}_{j}_{a.method}_s{a.seed}"
        row = {"pair": f"{i}-{j}", "method": a.method, "seed": a.seed, "status": res.status,
               "chosen": res.chosen, "reason": res.reason, "expansions": res.search.expansions,
               "t_search": round(res.t_search, 3), "t_pso": round(res.t_pso, 3),
               "t_global": round(res.t_total, 3), "length": round(res.path.length, 2) if res.path else "",
               "J_P0": round(res.J.get("P0", math.nan), 4), "J_G": round(res.J.get("G", math.nan), 4),
               "J_Ps": round(res.J.get("P_s", math.nan), 4), "dev_Ps_P0": round(res.deviation_ps_p0, 3),
               "failsafe": res.failsafe}
        rows.append(row)
        print(row, flush=True)
        if res.path is not None:
            res.path.to_csv(out / f"{name}.csv")
            res.path.to_json(out / f"{name}.json")
        draw(gm, res, s, g, f"{A.name} -> {B.name} ({a.method}, {res.status})", out / f"{name}.png", P)
    if rows:
        with open(out / f"stats_{a.method}_s{a.seed}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        t = np.array([r["t_global"] for r in rows])
        print(f"t_global: median {np.median(t):.2f} s, p95 {np.percentile(t, 95):.2f} s, "
              f"berhasil {sum(r['status'] == 'OK' for r in rows)}/{len(rows)}")


if __name__ == "__main__":
    main()
