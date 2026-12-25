"""Ablasi: validator pada P0 (Hybrid A*) aktif vs dinonaktifkan. Eksploratif, BUKAN set evaluasi naskah.

    python -m scripts.eksp_tanpa_validator --jobs 4 --out hasil_eksperimen/tanpa_validator
Tiap instans dijalankan dua kali (validate_p0 True/False). Jalur P0 lalu diaudit di luar perencana:
validator penuh + clearance poligon di SEMUA sampel (tanpa prafilter lingkaran).
Metode P hanya dijalankan pada instans yang P0-nya ditolak validator dan pada --p-lolos instans yang lolos.
"""
import argparse
import csv
import math
import multiprocessing as mp
import os
import time
from collections import Counter
from pathlib import Path

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np
from scipy.ndimage import label

from hapso.env.grid_map import GridMap
from hapso.params import load_params
from hapso.path.validator import polygon_clearance, validate
from hapso.planner import plan
from hapso.search.hybrid_astar import clearance

RES, SIDE = 0.2, 30.0
GROUPS = [("celah", 1.7), ("celah", 2.0), ("celah", 2.5), ("padat", 0.10), ("padat", 0.20), ("padat", 0.30)]


def make_map(kind, val, rng):
    """Peta 30 x 30 m berdinding tebal. celah: dinding miring dengan celah val x lebar bodi; padat: lingkaran acak."""
    n = int(SIDE / RES)
    xy = (np.arange(n) + 0.5) * RES
    X, Y = np.meshgrid(xy, xy)
    g = np.zeros((n, n), np.int8)
    if kind == "celah":
        phi = rng.uniform(-math.pi / 6, math.pi / 6)
        ox, oy = SIDE / 2 + rng.uniform(-1, 1), SIDE / 2 + rng.uniform(-4, 4)
        a = (X - ox) * math.cos(phi) + (Y - oy) * math.sin(phi)      # tegak lurus dinding
        b = -(X - ox) * math.sin(phi) + (Y - oy) * math.cos(phi)     # sepanjang dinding
        g[(np.abs(a) <= 1.0) & (np.abs(b) >= val * 1.455 / 2)] = 1
    else:
        while g.mean() < val:
            r = rng.uniform(0.3, 1.2)
            g[np.hypot(X - rng.uniform(0, SIDE), Y - rng.uniform(0, SIDE)) <= r] = 1
    pad = int(4.0 / RES)      # dinding tebal: radius periksa poligon tidak keluar peta (menghasilkan -inf palsu)
    return GridMap(np.pad(g, pad, constant_values=1), RES, (-pad * RES, -pad * RES))


def make_instance(kind, val, i):
    """Pose awal kiri dan tujuan kanan yang bebas tabrakan dan terhubung pada peta terinflasi."""
    P = load_params()
    for t in range(500):
        rng = np.random.default_rng([2026, GROUPS.index((kind, val)), i, t])
        gm = make_map(kind, val, rng)
        lab, _ = label(gm.inflated_free(P.inflation_radius), structure=np.ones((3, 3)))
        ps = []
        for lo in (2.5, SIDE - 7.5):
            for _ in range(50):
                q = (rng.uniform(lo, lo + 5), rng.uniform(3, SIDE - 3), rng.uniform(-math.pi / 4, math.pi / 4))
                if clearance(gm, [q[0]], [q[1]], [q[2]], P.env.circle_x, P.env.rho)[0] >= P.env.d_margin:
                    ps.append(q)
                    break
        if len(ps) == 2:
            l = [lab[r, c] for c, r in (gm.world_to_grid(q[0], q[1]) for q in ps)]
            if l[0] and l[0] == l[1]:
                return gm, ps[0], ps[1], None
    return None


def g5_instance(pair):
    from hapso.env.campus import load_campus, plan_region
    P = load_params()
    full, cps, _ = load_campus()
    A, B = cps[pair[0]], cps[pair[1]]
    gm, ep, _ = plan_region(full, P, (A.x, A.y), (B.x, B.y), 30.0)
    return (gm, *ep)


def audit(path, P, gm):
    """(lolos validator, clearance poligon min semua sampel, jumlah sampel < d_margin, jenis pelanggaran)"""
    vp = P.vehicle
    v = validate(path, P, gm)
    reach = abs(vp.body_rear_x) + vp.e + vp.wheel_diameter + P.env.d_margin + gm.resolution   # sama dengan validator
    d = np.array([polygon_clearance(gm, path.x[k], path.y[k], path.theta[k], path.delta[k], vp, reach)
                  for k in range(len(path))])
    return v.ok, float(d.min()), int((d < P.env.d_margin).sum()), "+".join(v.kinds())


def job(a):
    group, i, cap, method = a
    P = load_params()
    inst = g5_instance(i) if group == "G5 kampus" else make_instance(*group, i)
    name = group if isinstance(group, str) else f"{group[0]} {group[1]}"
    row = {"kelompok": name, "instans": str(i), "metode": method}
    if inst is None:
        return {**row, "cari": "instans_tidak_terbentuk"}
    gm, s, g, hh = inst
    gm.edt()
    kw = dict(method=method, seed=0, heuristic=hh, max_expansions=cap)
    A = plan(P, gm, s, g, validate_p0=True, **kw)
    row.update(cari=A.search.reason, ekspansi=A.search.expansions)
    if A.p0 is None:                       # pencarian gagal: validator tidak pernah terpanggil
        return row
    B = plan(P, gm, s, g, validate_p0=False, **kw)
    same = len(A.p0) == len(B.p0) and all(np.array_equal(getattr(A.p0, k), getattr(B.p0, k))
                                          for k in ("x", "y", "theta", "kappa"))
    t0 = time.perf_counter()
    validate(A.p0, P, gm)
    tv = time.perf_counter() - t0
    ok, dmin, nbad, kinds = audit(A.p0, P, gm)
    row.update(P0_identik=same, P0_lolos=ok, P0_dmin=round(dmin, 4), P0_n_langgar=nbad, P0_n=len(A.p0),
               pelanggaran=kinds, J_P0=round(A.J["P0"], 4), panjang=round(A.p0.length, 2),
               t_validasi=round(tv, 4), t_total_on=round(A.t_total, 3),
               status_on=A.status, pilih_on=A.chosen, status_off=B.status, pilih_off=B.chosen)
    if method == "P":
        row.update(J_G=round(A.J["G"], 4), G_lolos=A.validation["G"].ok)
    if B.path is not None:
        okb, db, _, _ = audit(B.path, P, gm)
        row.update(kirim_off_lolos=okb, kirim_off_dmin=round(db, 4))
    return row


def main():
    from scripts.run_global import G5_PAIRS
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--cap", type=int, default=40000, help="batas ekspansi (deterministik)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--p-lolos", type=int, default=6)
    ap.add_argument("--out", default="hasil_eksperimen/tanpa_validator")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = [("G5 kampus", p, a.cap, "B0") for p in G5_PAIRS]
    jobs += [(g, i, a.cap, "B0") for i in range(a.n) for g in GROUPS]
    key = {(j[0] if isinstance(j[0], str) else f"{j[0][0]} {j[0][1]}", str(j[1])): j for j in jobs}
    with mp.Pool(a.jobs) as pool:
        b0 = pool.map(job, jobs, chunksize=1)
        rej = [r for r in b0 if r.get("P0_lolos") is False]
        acc = [r for r in b0 if r.get("P0_lolos") and r["kelompok"] != "G5 kampus"][:a.p_lolos]
        pj = [key[(r["kelompok"], r["instans"])][:3] + ("P",) for r in rej + acc]
        pr = pool.map(job, pj, chunksize=1)
    rows = b0 + pr
    cols = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "hasil.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        w.writerows(rows)
    print("kelompok | n | rute ditemukan | OK dgn validator | OK tanpa | ditolak | ditolak & menabrak")
    for g in dict.fromkeys(r["kelompok"] for r in b0):
        R = [r for r in b0 if r["kelompok"] == g]
        F = [r for r in R if "P0_lolos" in r]
        X = [r for r in F if not r["P0_lolos"]]
        print(g, len(R), len(F), sum(r["status_on"] == "OK" for r in F), sum(r["status_off"] == "OK" for r in F),
              len(X), sum(r["P0_dmin"] <= 0 for r in X), sep=" | ")
    F = [r for r in b0 if "P0_lolos" in r]
    X = [r for r in F if not r["P0_lolos"]]
    print("alasan cari:", Counter(r["cari"] for r in b0), "| P0 identik:", all(r["P0_identik"] for r in F))
    print("pelanggaran:", Counter(r["pelanggaran"] for r in X), "| dmin ditolak:", sorted(r["P0_dmin"] for r in X))
    print("lolos validator tetapi audit penuh < d_margin:", sum(r["P0_lolos"] and r["P0_n_langgar"] > 0 for r in F))
    print("J_P0 median lolos/ditolak:", *(np.median([r["J_P0"] for r in S]) if S else None
                                             for S in ([r for r in F if r["P0_lolos"]], X)))
    print("t_validasi median, p95 (s):", np.percentile([r["t_validasi"] for r in F], [50, 95]).round(3),
          "t_total median:", np.median([r["t_total_on"] for r in F]))
    print("metode P:", Counter((r.get("P0_lolos"), r.get("G_lolos"), r.get("status_on"), r.get("pilih_on"),
                                r.get("status_off"), r.get("pilih_off"), r.get("kirim_off_lolos")) for r in pr))


if __name__ == "__main__":
    main()
