"""Penyetelan pembanding tambahan B4 (A*-PSO dasar) dan B5 (Field D* + DWA) pada 78 instans G set tuning.

    python -m scripts.setel_pembanding --jobs 4
Aturan pilih sama dengan B1/B2 (scripts/setel_evaluasi.py) dan ditetapkan sebelum hasil dilihat: jalur yang lolos validator terbanyak, lalu J
median terkecil. Usaha: B4 tiga jarak simpul x 3 seed (seperti B2), B5 sembilan konfigurasi (seperti B1).
Hasil dikunci di configs/planner_pembanding.yaml = planner_evaluasi_sr10.yaml + b4_spacing + b5.
"""
import argparse
import json
from pathlib import Path

import pandas as pd

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.params import planner_config_path

B4 = {"B4a": None, "B4b": 5.0, "B4c": 3.0}
B5 = {f"B5_l{la}_d{wd}": {"lookahead": la, "w_dist": wd} for la in (1.5, 2.25, 3.0) for wd in (0.2, 0.6, 1.8)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--out", default="hasil_evaluasi/pembanding/tuning")
    a = ap.parse_args()
    out = Path(a.out)
    scs = [s for s in S.load(split="tuning") if s["group"][0] == "G"]
    kw = dict(cfg="evaluasi_sr10", jobs=a.jobs, audit_seed=None)
    for (k, v), c in zip(B4.items(), ("B2a", "B2b", "B2c")):                 # simpul A* sama dengan tuning B2: cache dipakai ulang
        R.execute(scs, ["B4"], a.seeds, out / f"{k}.csv", over={"baselines": {"b2_spacing": v}}, cache=f"out/eval_cache/tuning_{c}", **kw)
    for k, v in B5.items():
        R.execute(scs, ["B5"], [0], out / f"{k}.csv", over={"baselines": {"b5": v}}, cache="out/eval_cache/tuning_B2a", **kw)
    rows = []
    for k in (*B4, *B5):
        d = pd.read_csv(out / f"{k}.csv")
        own = d[d.chosen == "G"]
        m = own.groupby("id")[["J", "panjang", "d_rata", "kappa_maks", "J_smooth"]].median()
        rows.append({"konfigurasi": k, "run": len(d), "jalur_lolos": len(own), "t_median": round(float(d.t_global.median()), 3),
                     **{c: round(float(m[c].median()), 4) for c in m}})
    T = pd.DataFrame(rows).set_index("konfigurasi")
    pick = {n: T.loc[list(B)].sort_values(["jalur_lolos", "J"], ascending=[False, True]).index[0] for n, B in (("B4", B4), ("B5", B5))}
    T["dipilih"] = [k in pick.values() for k in T.index]
    T.to_csv(out / "ringkasan.csv")
    print(T.to_string(), pick)
    y = planner_config_path("evaluasi_sr10").read_text(encoding="utf-8").replace("\r\n", "\n").rstrip()
    sp = B4[pick["B4"]]
    y += (f"\n  b4_spacing: {'null' if sp is None else sp}   # jarak simpul tambahan A*-PSO dasar (m), scripts/setel_pembanding.py\n"
          f"  b5: {json.dumps(B5[pick['B5']])}   # Field D* + DWA: titik pandu (m), bobot dist\n")
    planner_config_path("pembanding").write_text(y, encoding="utf-8")


if __name__ == "__main__":
    main()
