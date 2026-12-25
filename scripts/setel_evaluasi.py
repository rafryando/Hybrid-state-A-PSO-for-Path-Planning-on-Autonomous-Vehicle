"""Tahap penyetelan eksperimen: hanya set tuning (78 instans G). Mengunci configs/planner_evaluasi.yaml.

    python -m scripts.setel_evaluasi --jobs 4
1. epsilon = 1% median J_smooth / J_steering P0.  2. Set bobot W1-W3 untuk metode P.  3. Sembilan konfigurasi B1 dan
tiga konfigurasi B2. Aturan pemilihan ditetapkan sebelum hasil dilihat:
P: kappa maks median terkecil di antara set yang panjang dan clearance-nya setara (< 1%) dengan yang terbaik;
B1/B2: jumlah jalur sendiri yang lolos validator terbanyak, lalu J median terkecil.
"""
import argparse
import json
import pickle
import re
from pathlib import Path

import numpy as np
import pandas as pd

from hapso.baselines import b2_apso
from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.optim.objective import epsilon_from_tuning, path_components
from hapso.params import planner_config_path
from hapso.path.builder import from_segments

B1 = {f"B1_o{o}_k{k}": (o, 100.0, 1.0, k) for o in (0.05, 0.2, 1.0) for k in (0.85, 0.7, 0.55)}
B2 = {"B2a": None, "B2b": 5.0, "B2c": 3.0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--out", default="hasil_evaluasi/tuning")
    a = ap.parse_args()
    out, cache = Path(a.out), Path("out/eval_cache/tuning")
    out.mkdir(parents=True, exist_ok=True)
    scs = [s for s in S.load(split="tuning") if s["group"][0] == "G"]
    kw = dict(cfg="tuned", jobs=a.jobs, audit_seed=None)
    # P0 dan A* sekali saja; dipakai semua konfigurasi
    R.execute(scs, ["B0"], [0], out / "B0.csv", cache=cache, **kw)
    P = R.params("tuned")
    sm, st = [], []
    for sc in scs:
        res = pickle.loads((cache / f"{sc['id'].replace('%', 'pc')}.pkl").read_bytes())["search"]
        if res.success:
            c = path_components(from_segments(res.segments, P, 0), P, S.instance(sc, P)[0])
            sm.append(float(c.smooth))
            st.append(float(c.steer))
    eps = {"eps_S": round(epsilon_from_tuning(sm), 4), "eps_delta": round(epsilon_from_tuning(st), 4)}
    print("epsilon", eps, "dari", len(sm), "P0", flush=True)
    for w in ("W1", "W2", "W3"):
        R.execute(scs, ["P"], a.seeds, out / f"P_{w}.csv", over={"pso": {**eps, "weights": w}}, cache=cache, **kw)
    for k, v in B1.items():
        R.execute(scs, ["B1"], [0], out / f"{k}.csv", over={"pso": eps, "baselines": {"b1_weights": v}}, cache=cache, **kw)
    for k, v in B2.items():
        # simpul B2 bergantung jaraknya: cache terpisah, pencarian Hybrid A* dipakai ulang
        c2 = Path(f"out/eval_cache/tuning_{k}")
        c2.mkdir(parents=True, exist_ok=True)
        for sc in scs:
            f = f"{sc['id'].replace('%', 'pc')}.pkl"
            if not (c2 / f).exists():
                d = pickle.loads((cache / f).read_bytes())
                gm, s, g, _ = S.instance(sc, P)
                (c2 / f).write_bytes(pickle.dumps({"search": d["search"], "astar": b2_apso.prepare(P, gm, s, g, v)}))
        R.execute(scs, ["B2"], a.seeds, out / f"{k}.csv", over={"pso": eps, "baselines": {"b2_spacing": v}},
                  cache=c2, **kw)

    rows = []
    for k in ("P_W1", "P_W2", "P_W3", *B1, *B2):
        d = pd.read_csv(out / f"{k}.csv")
        own = d[d.chosen == "G"]
        m = own.groupby("id")[["J", "panjang", "d_rata", "kappa_maks", "J_smooth"]].median()
        rows.append({"konfigurasi": k, "run": len(d), "jalur_sendiri_lolos": len(own), "failsafe": int(d.failsafe.sum()),
                     **{c: round(float(m[c].median()), 4) for c in m}})
    T = pd.DataFrame(rows).set_index("konfigurasi")
    p = T.loc[["P_W1", "P_W2", "P_W3"]]
    # bandingkan panjang/clearance pada instans yang sama di ketiga set
    M = {k: pd.read_csv(out / f"{k}.csv").query("chosen == 'G'").groupby("id")[["panjang", "d_rata", "kappa_maks"]].median()
         for k in p.index}
    ids = sorted(set.intersection(*(set(m.index) for m in M.values())))
    med = pd.DataFrame({k: m.loc[ids].median() for k, m in M.items()}).T
    eq = med[(med.panjang <= 1.01 * med.panjang.min()) & (med.d_rata >= 0.99 * med.d_rata.max())]
    w = (eq if len(eq) else med).kappa_maks.idxmin()[2:]
    pick = {n: T.loc[list(B)].sort_values(["jalur_sendiri_lolos", "J"], ascending=[False, True]).index[0]
            for n, B in (("B1", B1), ("B2", B2))}
    T["dipilih"] = [k in (f"P_{w}", *pick.values()) for k in T.index]
    T.to_csv(out / "ringkasan.csv")
    med.round(4).to_csv(out / "bobot_instans_sama.csv")
    print(T, "\n", med, len(ids), "\npilih", w, pick)

    y = planner_config_path("tuned").read_text(encoding="utf-8").replace("\r\n", "\n")
    for key, v in (("eps_S", eps["eps_S"]), ("eps_delta", eps["eps_delta"]), ("weights", w)):
        y, n = re.subn(rf"(?m)^  {key}: .*$", f"  {key}: {v}   # dikunci dari set tuning (scripts/setel_evaluasi.py)", y)
        assert n == 1, key
    y = ("# Konfigurasi TERKUNCI untuk evaluasi (Subbab 3.3), dibuat scripts/setel_evaluasi.py dari planner_tuned.yaml.\n"
         "# Jangan diubah setelah evaluasi dimulai.\n" + y.rstrip() +
         f"\n\nbaselines:                     # dipilih di set tuning\n"
         f"  b1_weights: {list(B1[pick['B1']])}   # (w_o, w_k, w_s, f_k)\n"
         f"  b2_spacing: {'null' if B2[pick['B2']] is None else B2[pick['B2']]}   # jarak simpul tambahan (m)\n")
    planner_config_path("evaluasi").write_text(y, encoding="utf-8")
    (out / "terkunci.json").write_text(json.dumps({**eps, "weights": w, **pick, "n_p0": len(sm)}, indent=2))


if __name__ == "__main__":
    main()
