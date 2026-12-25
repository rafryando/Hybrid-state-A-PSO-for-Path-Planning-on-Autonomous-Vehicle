"""Diagnosis (tambahan, set tuning): pengaruh jarak sambung s_rejoin pada manuver mundur RP2.

    python -m scripts.eksp_s_rejoin --jobs 4
s_rejoin naskah = max(3 m, 2 x panjang kendaraan) = 5.14 m, dihitung dari sampel tabrakan pertama k_hit.
Tidak mengubah konfigurasi evaluasi; hanya menguji dugaan sebab temuan "semua perbaikan RP2 memuat mundur".
"""
import argparse
from pathlib import Path

import pandas as pd

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="hasil_evaluasi/tambahan")
    a = ap.parse_args()
    scs = [s for s in S.load(split="tuning") if s["group"] in ("L1", "L2", "L3") and s["variation"] != "5 m"]
    rows = []
    for cfg in ("evaluasi", "rev14"):
        for sr in (5.14, 8.0, 10.0, 12.0, 15.0):
            f = Path(a.out) / f"s_rejoin_{cfg}_{sr:g}.csv"
            R.execute(scs, ["RP2"], [0], f, cfg=cfg, over={"replan": {"s_rejoin_min": sr}}, jobs=a.jobs, audit_seed=None,
                      cache=Path("out/eval_cache") / f"s_rejoin_{cfg}", chunk=1, log=lambda *_: None)
            d = pd.read_csv(f)
            ok = d[d.status_rep == "OK"]
            rows.append({"config": cfg, "s_rejoin (m)": sr, "instans": len(d), "tanpa HOLD (%)": 100 * len(ok) / len(d),
                         "run dengan mundur (%)": 100 * (ok.ganti_mode > 0).mean(), "tambahan panjang (m)": ok.tambah_panjang.median(),
                         "t_rep p95 (s)": ok.t_rep.quantile(0.95), "% jalur diganti": ok.pct_ganti.median()})
            print(rows[-1], flush=True)
    pd.DataFrame(rows).round(3).to_csv(Path(a.out) / "s_rejoin_ringkas.csv", index=False)
