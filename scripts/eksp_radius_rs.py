"""Uji perbaikan PSO: radius sambungan Reeds-Shepp 4.0 m (dan jarak key node 3 m) vs R_min.

    python -m scripts.eksp_radius_rs --out hasil_eksperimen/radius_rs
Instans sintetis 20-49 (tidak dipakai saat mencari perbaikan; instans 0-19 = set pencarian) + 10 rute G5.
J semua lengan dinormalisasi dengan P0 lengan asli instans yang sama. Eksploratif, BUKAN set evaluasi naskah.
"""
import argparse
import csv
import dataclasses as dc
import multiprocessing as mp
from pathlib import Path

from scripts.eksp_tanpa_validator import g5_instance, make_instance   # atur thread BLAS lebih dulu

import numpy as np
from scipy.stats import wilcoxon

from hapso.optim.objective import normalizer_from_p0, path_components
from hapso.params import load_params
from hapso.path.validator import validate
from hapso.planner import plan

ARMS = {"asli": (None, 5.0), "R4": (4.0, 5.0), "R4+node3": (4.0, 3.0)}      # (rs_radius, node_spacing_max)


def job(a):
    group, i, cap, seed = a
    P0 = load_params()
    gm, s, g, hh = g5_instance(i) if group == "G5 kampus" else make_instance(*group, i)
    gm.edt()
    rows, norm = [], None
    for arm, (R, d) in ARMS.items():
        P = dc.replace(P0, search=dc.replace(P0.search, rs_radius=R), pso=dc.replace(P0.pso, node_spacing_max=d))
        r = plan(P, gm, s, g, method="P", seed=seed, heuristic=hh, max_expansions=cap)
        if arm == "asli" and r.p0 is not None:
            norm = normalizer_from_p0(r.p0, P, gm)
        row = {"kelompok": group if isinstance(group, str) else f"{group[0]} {group[1]}", "instans": str(i),
               "lengan": arm, "ditemukan": r.p0 is not None, "status": r.status, "pilih": r.chosen,
               "failsafe": r.failsafe, "ekspansi": r.search.expansions, "t": round(r.t_total, 3)}
        if r.path is not None and norm is not None:
            row.update(J=float(norm.J(path_components(r.path, P0, gm))), panjang=r.path.length,
                       panjang_P0=r.p0.length, henti=int(r.path.stop[:-1].sum()),
                       ganti_mode=int((np.diff(r.path.sigma) != 0).sum()),
                       kappa_maks=float(np.abs(r.path.kappa).max()), layak=validate(r.path, P0, gm).ok)
        rows.append(row)
    return rows


def main():
    from scripts.run_global import G5_PAIRS
    ap = argparse.ArgumentParser()
    ap.add_argument("--dari", type=int, default=20)
    ap.add_argument("--sampai", type=int, default=50)
    ap.add_argument("--cap", type=int, default=40000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="hasil_eksperimen/radius_rs")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = [("G5 kampus", q, a.cap, a.seed) for q in reversed(G5_PAIRS)]
    jobs += [(g, i, a.cap, a.seed) for i in range(a.dari, a.sampai) for g in (("celah", 2.0), ("celah", 2.5), ("padat", 0.10))]
    with mp.Pool(a.jobs) as pool:
        res = pool.map(job, jobs, chunksize=1)
    rows = [r for rs in res for r in rs]
    cols = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "hasil.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        w.writerows(rows)
    for title, g5 in (("G5", True), ("sintetis", False)):
        T = [rs for rs in res if (rs[0]["kelompok"] == "G5 kampus") == g5]
        S = [rs for rs in T if all("J" in r for r in rs)]
        print(f"== {title}: {len(T)} instans, {len(S)} berhasil di semua lengan")
        for k, arm in enumerate(ARMS):
            R = [rs[k] for rs in S]
            m = lambda c: f"{np.median([r[c] for r in R]):.3f} (rata {np.mean([r[c] for r in R]):.3f})"
            e = np.array([rs[k]["J"] - rs[0]["J"] for rs in S])
            e[np.abs(e) < 1e-3] = 0
            p = wilcoxon(e, zero_method="pratt").pvalue if e.any() else 1.0
            print(f"{arm}: ditemukan {sum(rs[k]['ditemukan'] for rs in T)} | PSO terpakai {sum(r['pilih'] == 'G' for r in R)}"
                  f" failsafe {sum(r['failsafe'] for r in R)} layak {sum(r['layak'] for r in R)} | J {m('J')}"
                  f" turun/naik {(e < 0).sum()}/{(e > 0).sum()} p={p:.2g} | panjang {m('panjang')} | henti {m('henti')}"
                  f" | ganti mode {m('ganti_mode')} | t {m('t')}")


if __name__ == "__main__":
    main()
