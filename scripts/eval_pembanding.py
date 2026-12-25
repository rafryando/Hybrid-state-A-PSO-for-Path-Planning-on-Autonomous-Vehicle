"""Evaluasi pembanding tambahan: B4 (A*-PSO dasar), B5 (Field D* + DWA), dan RP3 (Field D* inkremental + DWA).

    python -m scripts.eval_pembanding --fase global    # 182 instans G: B4 30 seed, B5 1 kali
    python -m scripts.eval_pembanding --fase waktu     # semua metode global, seed 0, berselang-seling pada mesin dan beban yang sama
    python -m scripts.eval_pembanding --fase replan    # 147 L evaluasi + 126 L baru: RP0, RP1, RP2, RP3, seed 0
    python -m scripts.eval_pembanding --fase heading   # eksploratif (ditulis setelah hasil dilihat): B4 tanpa syarat heading ujung
    python -m scripts.eval_pembanding --fase inflasi   # sensitivitas di set TUNING: B2 dan B4 pada inflasi 1.03 m dan 1.19 m
Konfigurasi terkunci configs/planner_pembanding.yaml. B0-B3 dan P memakai hasil 30 seed yang sudah ada di hasil_evaluasi/global/runs.csv.
"""
import argparse
import multiprocessing as mp
from pathlib import Path

import numpy as np
import pandas as pd

from hapso.baselines import astar_pso, b2_apso
from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.params import Params

CFG = "pembanding"


class InflasiFootprint(Params):
    """Parameter sama, tetapi radius inflasi A* = rho + d_margin (lingkaran footprint), bukan setengah lebar bodi + d_margin."""
    inflation_radius = property(lambda self: self.env.rho + self.env.d_margin)


def _inflasi(sc):
    P, rows = R.params(CFG), []
    Q = InflasiFootprint(**{f: getattr(P, f) for f in P.__dataclass_fields__})
    gm, s, g, _ = S.instance(sc, P)
    gm.edt()
    for name, p in (("1.03", P), ("1.19", Q)):
        A = b2_apso.prepare(p, gm, s, g)
        for m, mod in (("B2", b2_apso), ("B4", astar_pso)):
            for seed in range(3):
                r = mod.run(p, gm, s, g, A, seed) if A.success else None
                rows.append({"id": sc["id"], "group": sc["group"], "method": m, "inflasi": name, "seed": seed, "terhubung": A.success,
                             "status": r.status if r else "HOLD", "viol": "+".join(r.validation["G"].kinds()) if r else ""})
    return rows


def _heading(sc):
    P, rows = R.params(CFG), []
    gm, s, g, _ = S.instance(sc, P)
    gm.edt()
    A = b2_apso.prepare(P, gm, s, g)
    if not A.success:
        return [{"id": sc["id"], "group": sc["group"], "heading": h, "status": "HOLD", "viol": "astar"} for h in ("diminta", "bebas")]
    a, b = A.nodes[1] - A.nodes[0], A.nodes[-1] - A.nodes[-2]
    ends = {"diminta": (s, g), "bebas": ((*s[:2], float(np.arctan2(a[1], a[0]))), (*g[:2], float(np.arctan2(b[1], b[0]))))}
    for h, (p, q) in ends.items():
        r = astar_pso.run(P, gm, p, q, A, 0)
        rows.append({"id": sc["id"], "group": sc["group"], "heading": h, "status": r.status, "viol": "+".join(r.validation["G"].kinds())})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fase", required=True, choices=["global", "waktu", "replan", "inflasi", "heading"])
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="hasil_evaluasi/pembanding")
    a = ap.parse_args()
    out = Path(a.out)
    kw = dict(cfg=CFG, jobs=a.jobs, log=lambda *m: print(*m, flush=True))
    G = [s for s in S.load(split="evaluasi") if s["group"][0] == "G"]
    if a.fase == "global":
        R.execute(G, ["B4", "B5"], range(30), out / "global.csv", cache="out/eval_cache/runs", **kw)
    elif a.fase == "waktu":
        R.execute(G, R.GLOBAL_METHODS, [0], out / "waktu_global.csv", cache="out/eval_cache/pembanding_waktu", audit_seed=None,
                  **{k: v for k, v in kw.items()})
    elif a.fase == "replan":
        L = [s for s in S.load(split="evaluasi") if s["group"][0] == "L"]
        for scs, cache in ((L, "runs"), (S.load("data/scenarios_baru"), "uji_baru")):
            R.execute(scs, R.LOCAL_METHODS, [0], out / "replan.csv", cache=f"out/eval_cache/{cache}", **kw)
    elif a.fase == "heading":
        with mp.Pool(a.jobs) as pool:
            pd.DataFrame([r for x in pool.imap(_heading, G) for r in x]).to_csv(out / "eksp_heading.csv", index=False)
    else:
        with mp.Pool(a.jobs) as pool:
            rows = [r for x in pool.imap(_inflasi, [s for s in S.load(split="tuning") if s["group"][0] == "G"]) for r in x]
        d = pd.DataFrame(rows)
        d.to_csv(out / "sens_inflasi.csv", index=False)
        print(d.assign(ok=d.status == "OK").pivot_table(index="method", columns="inflasi", values=["ok", "terhubung"], aggfunc="mean").round(3))


if __name__ == "__main__":
    main()
