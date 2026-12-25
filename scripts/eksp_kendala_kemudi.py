"""Ablasi batas lompatan sudut roda antarprimitif di pencarian Hybrid A*. Eksploratif, BUKAN set evaluasi.

    python -m scripts.eksp_kendala_kemudi --out hasil_eksperimen/kendala_kemudi
Batas 7.5 / 9.0 (naskah) / 16 deg / tanpa batas hanya diterapkan di pencarian; pembentuk jalur dan validator
tetap 9.0 deg, sehingga lompatan > 9.0 deg menjadi tanda henti. J memakai normalisasi P0 batas 9.0 deg
instans yang sama. Metode P (--p per kelompok) dibandingkan untuk 9.0 deg dan tanpa batas.
"""
import argparse
import csv
import math
import multiprocessing as mp
from collections import defaultdict
from pathlib import Path

from scripts.eksp_tanpa_validator import GROUPS, g5_instance, make_instance   # atur thread BLAS lebih dulu

import numpy as np
from scipy.stats import wilcoxon

from hapso.optim.objective import normalizer_from_p0, path_components
from hapso.params import load_params
from hapso.path.validator import validate
from hapso.planner import plan

LIMITS = {"7.5": 7.5, "9.0": 9.0, "16": 16.0, "tanpa": 180.0}
REF = "9.0"


def measure(path, P, gm, norm):
    """Metrik mentah + J berskala bersama + taksiran waktu tempuh dengan henti (hanya alat tafsir)."""
    c = path_components(path, P, gm)
    dd = np.degrees(np.abs(np.diff(path.delta, axis=0)).max(axis=1))
    ganti = np.diff(path.sigma) != 0
    lompat = (dd > math.degrees(P.steer_step_max) + 1e-6) & ~ganti & path.stop[1:]
    henti = path.stop[1:-1]
    vp = P.vehicle
    # tiap henti: kehilangan u_ref/a_dec (rem + percepatan simetris) + waktu putar roda di tempat
    t = (path.length / vp.u_ref + henti.sum() * vp.u_ref / vp.a_dec
         + dd[:-1][henti].sum() / math.degrees(vp.delta_dot_max))
    v = validate(path, P, gm)
    return {"panjang": path.length, "J": float(norm.J(c)), "J_smooth": float(c.smooth), "J_steer": float(c.steer),
            "ganti_mode": int(ganti.sum()), "henti_lompatan": int(lompat.sum()), "henti": int(henti.sum()),
            "waktu_taksir": float(t), "lolos": v.ok, "jenis": "+".join(v.kinds())}


def prim_jumps(segs, P):
    """Jumlah lompatan > batas naskah di antara primitif pencarian (tanpa segmen Reeds-Shepp)."""
    from hapso.vehicle.kinematics import steering_from_kappa
    n = 0
    for a, b in zip(segs[:-1], segs[1:]):
        if a.src == b.src == "prim" and a.mode == b.mode:
            d = steering_from_kappa(np.array([a.kappa, b.kappa]), P.vehicle.steer_axes)
            n += np.abs(d[1] - d[0]).max() > P.steer_step_max + 1e-9
    return int(n)


def job(a):
    group, i, cap, method = a
    P = load_params()
    name = group if isinstance(group, str) else f"{group[0]} {group[1]}"
    inst = g5_instance(i) if group == "G5 kampus" else make_instance(*group, i)
    if inst is None:
        return []
    gm, s, g, hh = inst
    gm.edt()
    lims = LIMITS if method == "B0" else {k: LIMITS[k] for k in (REF, "tanpa")}
    R = {k: plan(P, gm, s, g, method=method, seed=0, heuristic=hh, max_expansions=cap,
                 steer_step_search=None if k == REF else math.radians(v)) for k, v in lims.items()}
    norm = normalizer_from_p0(R[REF].p0, P, gm) if R[REF].p0 is not None else None
    rows = []
    for k, r in R.items():
        row = {"kelompok": name, "instans": str(i), "metode": method, "batas": k, "cari": r.search.reason,
               "ekspansi": r.search.expansions, "status": r.status, "pilih": r.chosen}
        path = r.p0 if method == "B0" else r.path
        if path is not None and norm is not None:
            row.update(measure(path, P, gm, norm), lompatan_prim=prim_jumps(r.search.segments, P))
        rows.append(row)
    return rows


def report(rows, method):
    D = defaultdict(dict)
    for r in rows:
        if r["metode"] == method:
            D[(r["kelompok"], r["instans"])][r["batas"]] = r
    lims = [k for k in LIMITS if any(k in d for d in D.values())]
    print(f"\n== {method}: {'rute P0' if method == 'B0' else 'jalur terkirim'}, {len(D)} instans")
    for g in dict.fromkeys(k[0] for k in D):
        S = [d for k, d in D.items() if k[0] == g]
        print(f"  {g}: n={len(S)} ditemukan", {k: sum(d[k]["cari"] in ("goal", "analytic") for d in S) for k in lims})
    for grp, sel in (("G5", lambda k: k[0] == "G5 kampus"), ("sintetis", lambda k: k[0] != "G5 kampus")):
        S = [d for k, d in D.items() if sel(k) and all("J" in d[x] for x in lims)]
        print(f"-- {grp}: {len(S)} instans berhasil di semua batas; median [batas], p Wilcoxon-Pratt vs {REF}")
        if not S:
            continue
        for m in ("ekspansi", "panjang", "J", "J_smooth", "J_steer", "ganti_mode", "lompatan_prim",
                  "henti_lompatan", "henti", "waktu_taksir"):
            ref = np.array([d[REF][m] for d in S], float)
            cells = []
            for k in lims:
                x = np.array([d[k][m] for d in S], float)
                e = np.where(np.abs(x - ref) < 1e-6, 0, x - ref)
                p = wilcoxon(e, zero_method="pratt").pvalue if np.count_nonzero(e) else 1.0
                cells.append(f"{k}: {np.median(x):.3f} (rata {x.mean():.3f}; turun {(e < 0).sum()}/naik {(e > 0).sum()}; p={p:.3g})")
            print(f"  {m}: " + " | ".join(cells))
        print("  lolos validator:", {k: sum(d[k]["lolos"] for d in S) for k in lims})


def main():
    from scripts.run_global import G5_PAIRS
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--cap", type=int, default=40000)
    ap.add_argument("--p", type=int, default=5, help="instans sintetis per kelompok celah 2.0, celah 2.5, padat 0.1")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="hasil_eksperimen/kendala_kemudi")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = [("G5 kampus", q, a.cap, "P") for q in reversed(G5_PAIRS)]
    jobs += [(g, i, a.cap, "P") for g in (("celah", 2.0), ("celah", 2.5), ("padat", 0.10)) for i in range(a.p)]
    jobs += [("G5 kampus", q, a.cap, "B0") for q in G5_PAIRS] + [(g, i, a.cap, "B0") for i in range(a.n) for g in GROUPS]
    with mp.Pool(a.jobs) as pool:
        rows = [r for rs in pool.imap(job, jobs, chunksize=1) for r in rs]
    cols = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "hasil.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        w.writerows(rows)
    report(rows, "B0")
    report(rows, "P")


if __name__ == "__main__":
    main()
