"""Uji replan RP2 pada rute kampus (hasil awal sempro).

Jalur awal: metode P seed 0 (dibangkitkan sekali). Rintangan lingkaran muncul di jalur pada d_hit
10 atau 15 m di depan kendaraan, offset lateral acak. Waktu nyata, t_bud dari konfigurasi; pose
kendaraan ditahan selama perencanaan ulang (hanya mengukur perencana).

    python -m scripts.sempro_replan_kampus --out hasil_sempro/replan
"""
import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np

from hapso.env.campus import load_campus, plan_region
from hapso.params import load_params, planner_name
from hapso.path.validator import validate
from hapso.planner import plan
from hapso.replan.local import LocalReplanner
from hapso.replan.sim import place_for_dhit

ROUTES = [(0, 45), (1, 4), (23, 29)]


def draw_case(gm, P, old, out, ob, title, fname):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
    from hapso.vehicle.footprint import footprint_polygons

    k = out.k
    h, w = gm.shape
    ext = (gm.origin[0], gm.origin[0] + w * gm.resolution, gm.origin[1], gm.origin[1] + h * gm.resolution)
    fig, ax = plt.subplots(figsize=(10, 5.6))
    ax.imshow(gm.grid != 0, cmap="Greys", origin="lower", extent=ext, vmin=0, vmax=1.6)
    ax.plot(old.x, old.y, "--", c="#666666", lw=1.4, label="jalur lama")
    if out.path is not None:
        ax.plot(out.path.x, out.path.y, c="#257de0", lw=2.2, label="jalur baru (Γ_baru)")
    if out.segment is not None:
        sg = out.segment
        fwd = np.where(sg.sigma > 0, 1.0, np.nan)
        ax.plot(sg.x * fwd, sg.y * fwd, c="#f47230", lw=2.4, label="segmen perbaikan (maju)")
        if (sg.sigma < 0).any():
            rev = np.where(sg.sigma < 0, 1.0, np.nan)
            ax.plot(sg.x * rev, sg.y * rev, ls=(0, (2, 1.5)), c="#f47230", lw=2.4, label="segmen perbaikan (mundur)")
        st = np.flatnonzero(out.path.stop)
        ax.plot(out.path.x[st], out.path.y[st], "D", ms=6, c="#191919", zorder=8, label="tanda henti")
    ax.add_patch(Circle(ob[:2], ob[2], fc="#ec4647", ec="#7b1d14", zorder=5, label="rintangan baru O_new"))
    ax.add_patch(Circle(ob[:2], ob[2] + P.env.rho + P.env.d_margin, fc="none", ec="#ec4647", ls=":", lw=1, zorder=5))
    kc = k["k_c"]
    for poly in footprint_polygons(old.x[kc], old.y[kc], old.theta[kc], old.delta[kc], P.vehicle):
        ax.add_patch(Polygon(np.asarray(poly.exterior.coords), fc="#00b894", ec="#00664f", alpha=0.6, zorder=6))
    for (name, key, mk), dy in zip((("k_c", "k_c", "o"), ("k_a", "k_a", "^"), ("k_hit", "k_hit", "x"), ("k_b", "k_b", "s")),
                                   (-16, 10, -16, -16)):
        if key in k:
            i = k[key]
            ax.plot(old.x[i], old.y[i], mk, c="#191919", ms=8, mfc="white" if mk != "x" else None, zorder=7)
            ax.annotate(name, (old.x[i], old.y[i]), xytext=(-6, dy), textcoords="offset points", fontsize=10,
                        color="#191919", zorder=9)
    pts = np.c_[old.x[kc:], old.y[kc:]][: int(40 / P.ds)]
    ax.set_xlim(pts[:, 0].min() - 6, pts[:, 0].max() + 6)
    ax.set_ylim(pts[:, 1].min() - 6, pts[:, 1].max() + 6)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(title, fontsize=11)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=9, frameon=False)
    fig.savefig(fname, dpi=200, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--per-route", type=int, default=5)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="hasil_sempro/replan")
    a = ap.parse_args()
    P = load_params()
    full, cps, _ = load_campus()
    out_dir = Path(a.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    rows, drawn = [], False
    for i, j in ROUTES:
        A, B = cps[i], cps[j]
        gm0, (s, g, hh), _ = plan_region(full, P, (A.x, A.y), (B.x, B.y))
        path = plan(P, gm0, s, g, method="P", seed=0, heuristic=hh).path
        for n in range(a.per_route):
            d_hit = (10.0, 15.0)[n % 2]
            s_obs = rng.uniform(15.0 + d_hit, path.length - 15.0)
            lat, rad = rng.uniform(-1.0, 1.0), rng.uniform(0.3, 0.8)
            gm = gm0.copy()
            gm.edt()
            ob, s_c, _ = place_for_dhit(P, gm, path, s_obs, lat, rad, d_hit)
            if s_c is None:
                continue
            kc = int(np.searchsorted(path.s, s_c))
            pose = (float(path.x[kc]), float(path.y[kc]), float(path.theta[kc]))
            lr = LocalReplanner(P, gm, path, g, "RP2", seed=n)
            t0 = time.perf_counter()
            out = lr.on_obstacles([ob], lambda: pose)
            t = time.perf_counter() - t0
            ok_valid = validate(out.path, P, gm).ok if out.path is not None else ""
            rows.append({"rute": f"{i}-{j}", "n": n, "d_hit": d_hit, "lateral": round(lat, 2), "radius": round(rad, 2),
                         "status": out.status, "action": out.action, "t_rep": round(out.t_rep, 4),
                         "pso": out.used_pso, "valid": ok_valid,
                         "mundur": bool(out.segment is not None and (out.segment.sigma < 0).any()),
                         "tanda_henti": int(out.path.stop.sum()) if out.path is not None else ""})
            print(rows[-1], flush=True)
            if out.status == "OK" and out.path is not None:
                draw_case(gm, P, path, out, ob,
                          f"Replan RP2 rute {i} → {j}: d_hit {d_hit:.0f} m, t_rep {t:.2f} s, status OK".replace(".", ","),
                          out_dir / f"replan_kampus_{i}_{j}_{n}.png")
                if not drawn:
                    drawn = True
    with open(out_dir / f"replan_kampus_RP2_{planner_name()}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    t = np.array([r["t_rep"] for r in rows])
    print(f"kampus RP2: OK {sum(r['status'] == 'OK' for r in rows)}/{len(rows)}, t_rep median {np.median(t):.3f} s, "
          f"p95 {np.percentile(t, 95):.3f} s, maks {t.max():.3f} s")


if __name__ == "__main__":
    main()
