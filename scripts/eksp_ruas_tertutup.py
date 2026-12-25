"""Tambahan (eksploratif): sisa jarak sambung setelah ruas tertutup vs manuver mundur RP2 pada s_rejoin 10 m.

    python -m scripts.eksp_ruas_tertutup
ruas = jarak sampel tabrakan pertama ke terakhir pada jalur lama; sisa = s_rejoin - ruas. L1 (10/15 m) dan L2, set evaluasi.
"""
import pickle
from pathlib import Path

import numpy as np
import pandas as pd

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.search.hybrid_astar import clearance

if __name__ == "__main__":
    P = R.params("evaluasi_sr10")
    rows = []
    for sc in S.load(groups=["L1", "L2"], split="evaluasi"):
        if sc["variation"] == "5 m":
            continue
        f = Path("out/eval_cache/runs") / f"{sc['id']}.pkl"
        prep = pickle.loads(f.read_bytes()) if f.exists() else R.prepare_local(sc, P)
        p, gm = prep["path"], S.instance(sc, P)[0]
        gm.add_obstacles([S.to_obstacle(prep["shapes"][0])], margin=P.env.d_safe + P.env.rho)
        b = np.flatnonzero(clearance(gm, p.x, p.y, p.theta, P.env.circle_x, P.env.rho) < P.env.d_margin)
        rows.append({"id": sc["id"], "skenario": f"{sc['group']} {sc['variation']}", "ruas_tertutup": float(p.s[b[-1]] - p.s[b[0]])})
    r = pd.DataFrame(rows).set_index("id")
    n = pd.read_csv("hasil_evaluasi/replan_sr10/runs.csv")
    n = n[(n.method == "RP2") & (n.status_rep == "OK")]
    r["sisa"] = P.s_rejoin - r.ruas_tertutup
    r["mundur"] = (n.ganti_mode > 0).groupby(n.id).mean()
    r.round(3).to_csv("hasil_evaluasi/tambahan/ruas_tertutup.csv")
    q = r.dropna()
    g = q.groupby(pd.cut(q.sisa, [-5, 2, 4, 5, 6], labels=["≤ 2", "2–4", "4–5", "5–6"]), observed=True)
    t = pd.DataFrame({"instans": g.size(), "run dengan mundur (%)": (100 * g.mundur.mean()).round(0)})
    t.index.name = "sisa jarak (m)"
    t.to_csv("hasil_evaluasi/tambahan/ruas_tertutup_ringkas.csv")
    print(r.groupby("skenario").ruas_tertutup.agg(["min", "median", "max"]).round(1), "\n", t)
