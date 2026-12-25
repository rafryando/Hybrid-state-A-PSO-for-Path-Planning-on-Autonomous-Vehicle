"""Perbandingan tiga opsi arsitektur: Hybrid A* + validator, Hybrid A* tanpa validator, A* biasa.
Eksploratif, BUKAN set evaluasi naskah.

    python -m scripts.eksp_tiga_opsi --out hasil_eksperimen/tiga_opsi
"Tanpa validator" = kandidat J terkecil (P0 atau G) langsung dikirim. A* = rute terpendek 8-tetangga pada peta
terinflasi 1.03 m (Dijkstra; panjangnya sama dengan A*), mentah dan dengan PSO metode P. PSO pada A* memakai
heading awal/tujuan instans sebagai tangen ujung dan normalisasi J dari P0 Hybrid A*.
Semua jalur diaudit validator naskah + uji heading (belokan di titik, heading awal dan tujuan).
"""
import argparse
import csv
import math
import multiprocessing as mp
import time
from collections import Counter
from pathlib import Path

from scripts.eksp_tanpa_validator import GROUPS, g5_instance, make_instance   # atur thread BLAS lebih dulu

import numpy as np

from hapso.geometry import wrap_angle
from hapso.optim.objective import normalizer_from_p0, path_components
from hapso.optim.pso import RoutePSO
from hapso.params import load_params
from hapso.path.builder import from_segments
from hapso.path.validator import validate
from hapso.planner import plan
from hapso.search.heuristic import HolonomicHeuristic
from hapso.search.hybrid_astar import Segment


def astar_path(P, gm, s, g):
    """Rute 8-tetangga sebagai segmen lurus (kappa 0) per arah. None bila tidak terhubung."""
    pts = HolonomicHeuristic(gm, g[:2], P.inflation_radius, 1.0).coarse_route(s[0], s[1])
    if len(pts) < 2:
        return None
    pts = np.vstack([s[:2], pts[1:-1], g[:2]])
    d = np.diff(pts, axis=0)
    pts = pts[np.r_[True, np.hypot(d[:, 0], d[:, 1]) > 1e-9]]
    d = np.diff(pts, axis=0)
    th = np.arctan2(d[:, 1], d[:, 0])
    cut = np.r_[0, np.flatnonzero(np.abs(wrap_angle(np.diff(th))) > 1e-6) + 1, len(d)]
    return from_segments([Segment(*pts[a], float(th[a]), 0.0, 1, "F", float(np.hypot(*(pts[b] - pts[a]))))
                          for a, b in zip(cut[:-1], cut[1:])], P, gm.version)


def astar_pso(p0, P, gm, s, g, norm):
    opt = RoutePSO(p0, P, gm, "P", 0)
    opt.norm = norm
    opt.blocks[0].t0, opt.blocks[-1].t1 = s[2], g[2]
    opt.cache = [opt._block(i, opt.X[i][None])[0] if opt.optimizable[i] else opt._p0_block(i)
                 for i in range(len(opt.blocks))]
    opt.run()
    return opt.path(map_version=gm.version)


def audit(path, P, gm, s, g, norm):
    v = validate(path, P, gm)
    tol = P.search.eps_theta + 1e-6
    # heading antar sampel 0.05 m paling besar kappa_max * ds = 1 deg; > 5 deg = belok di titik
    corner = int((np.abs(wrap_angle(np.diff(path.theta))) > tol).sum())
    ends = [abs(float(wrap_angle(path.theta[0] - s[2]))), abs(float(wrap_angle(path.theta[-1] - g[2])))]
    kinds = Counter(x[1] for x in v.violations)
    bad = list(kinds) + (["belok_di_titik"] if corner else []) + (["heading_ujung"] if max(ends) > tol else [])
    c = path_components(path, P, gm)
    return {"layak": not bad, "pelanggaran": "+".join(sorted(bad)), "belok_di_titik": corner,
            "sudut_ujung_maks": round(math.degrees(max(ends)), 1), "panjang": round(path.length, 3),
            "J": round(float(norm.J(c)), 4), "kappa_maks": round(float(np.abs(path.kappa).max()), 4),
            "d_min": round(v.d_min_poly, 4), "henti": int(path.stop[:-1].sum())}


def job(a):
    group, i, cap = a
    P = load_params()
    name = group if isinstance(group, str) else f"{group[0]} {group[1]}"
    inst = g5_instance(i) if group == "G5 kampus" else make_instance(*group, i)
    if inst is None:
        return []
    gm, s, g, hh = inst
    gm.edt()
    base = {"kelompok": name, "instans": str(i)}
    r = plan(P, gm, s, g, method="P", seed=0, heuristic=hh, max_expansions=cap)
    t0 = time.perf_counter()
    a0 = astar_path(P, gm, s, g)
    ta = time.perf_counter() - t0
    if r.p0 is None:
        return [{**base, "opsi": "pencarian", "hybrid": False, "astar": a0 is not None}]
    norm = normalizer_from_p0(r.p0, P, gm)
    raw = r.p0 if r.J["P0"] <= r.J["G"] else r.g
    sent = [("HA* P0 saja", r.p0, r.t_search), ("HA*+PSO+validator", r.path, r.t_total),
            ("HA*+PSO tanpa validator", raw, r.t_total)]
    if a0 is not None:
        t1 = time.perf_counter()
        ag = astar_pso(a0, P, gm, s, g, norm)
        sent += [("A* mentah", a0, ta), ("A*+PSO", ag, ta + time.perf_counter() - t1)]
    rows = [{**base, "opsi": "pencarian", "hybrid": True, "astar": a0 is not None}]
    for o, p, t in sent:
        rows.append({**base, "opsi": o, "terkirim": p is not None, "t": round(t, 3),
                     **(audit(p, P, gm, s, g, norm) if p is not None else {})})
    return rows


def main():
    from scripts.run_global import G5_PAIRS
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--cap", type=int, default=40000)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="hasil_eksperimen/tiga_opsi")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = [("G5 kampus", q, a.cap) for q in reversed(G5_PAIRS)] + [(g, i, a.cap) for i in range(a.n) for g in GROUPS]
    with mp.Pool(a.jobs) as pool:
        rows = [r for rs in pool.imap(job, jobs, chunksize=1) for r in rs]
    cols = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "hasil.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        w.writerows(rows)
    S = [r for r in rows if r["opsi"] == "pencarian"]
    print("rute ditemukan: n", len(S), "| hybrid", sum(r["hybrid"] for r in S), "| A*", sum(r["astar"] for r in S))
    for title, sel in (("G5", lambda r: r["kelompok"] == "G5 kampus"), ("sintetis", lambda r: r["kelompok"] != "G5 kampus")):
        print("==", title, "(hanya instans yang rutenya ditemukan Hybrid A*)")
        for o in ("HA* P0 saja", "HA*+PSO+validator", "HA*+PSO tanpa validator", "A* mentah", "A*+PSO"):
            R = [r for r in rows if r["opsi"] == o and sel(r)]
            K = [r for r in R if r["terkirim"]]
            if not K:
                print(o, "-"); continue
            md = lambda k: round(float(np.median([r[k] for r in K])), 3)
            print(f"{o}: n={len(R)} terkirim={len(K)} layak={sum(r['layak'] for r in K)} | median panjang {md('panjang')}"
                  f" J {md('J')} t {md('t')} belok_di_titik {md('belok_di_titik')} henti {md('henti')} |",
                  dict(Counter(r["pelanggaran"] for r in K if not r["layak"])))


if __name__ == "__main__":
    main()
