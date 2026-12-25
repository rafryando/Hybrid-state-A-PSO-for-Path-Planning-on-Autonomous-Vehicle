"""Uji rumus s_rejoin (set tuning): dihitung dari sampel tabrakan pertama ("awal", naskah) atau dari akhir ruas tertutup ("akhir").

    python -m scripts.eksp_acuan_rejoin --jobs 3
36 instans tuning L1 (10/15 m), L2, L3 x 3 seed. RP0 dan RP1 sebagai pembanding.
Aturan pemilihan, ditetapkan sebelum hasil terlihat: (1) jumlah instans tanpa HOLD (>= 2/3 seed) tidak kurang dari "awal 10 m";
(2) persen perbaikan yang memuat mundur paling kecil; (3) bila selisihnya <= 5 poin, pilih s_rejoin terpendek.
"""
import argparse
from pathlib import Path

import pandas as pd

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.experiments import stats as T

VAR = [("awal", 5.14), ("awal", 10.0), ("akhir", 5.14), ("akhir", 6.0), ("akhir", 7.0), ("akhir", 8.0), ("akhir", 10.0)]
SEEDS = [0, 1, 2]
# tambahan, ditulis setelah hasil VAR terlihat: semua HOLD pada "akhir" >= 6 m berasal dari k_b yang melewati ujung jalur.
# Tidak ikut aturan pemilihan.
TAMBAHAN = [("akhir", 5.14), ("akhir", 6.0), ("akhir", 8.0)]


def ringkas(d, nama):
    ok = d[d.status_rep == "OK"]
    r = {"varian": nama, "run": len(d), "instans tanpa HOLD": int(((d.status_rep == "OK").groupby(d.id).mean() >= 0.5).sum()),
         "run tanpa HOLD (%)": 100 * len(ok) / len(d), "mundur (%)": 100 * (ok.ganti_mode > 0).mean()}
    for g in ("L1", "L2", "L3"):
        r[f"mundur {g} (%)"] = 100 * (ok[ok.group == g].ganti_mode > 0).mean()
    M = ok.groupby("id")[["tambah_panjang", "dev_lateral", "pct_ganti", "henti"]].median().median()
    return {**r, "tambahan panjang (m)": M.tambah_panjang, "deviasi lateral (m)": M.dev_lateral, "% jalur diganti": M.pct_ganti,
            "tanda henti": M.henti, "t_rep median (s)": d.t_rep.median(), "t_rep p95 (s)": d.t_rep.quantile(0.95), "t_rep maks (s)": d.t_rep.max()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", default="hasil_evaluasi/tambahan/acuan_rejoin")
    a = ap.parse_args()
    out = Path(a.out)
    scs = [s for s in S.load(split="tuning") if s["group"] in ("L1", "L2", "L3") and s["variation"] != "5 m"]
    kw = dict(cfg="evaluasi_sr10", jobs=a.jobs, audit_seed=None, cache=Path("out/eval_cache/s_rejoin_evaluasi"), chunk=3)
    R.execute(scs, ["RP0", "RP1"], SEEDS, out / "pembanding.csv", **kw)
    D = {}
    for ref, s in VAR:
        f = out / f"{ref}_{s:g}.csv"
        R.execute(scs, ["RP2"], SEEDS, f, over={"replan": {"s_rejoin_ref": ref, "s_rejoin_min": s}}, **kw)
        D[f"{ref} {s:g} m"] = pd.read_csv(f)
    b = pd.read_csv(out / "pembanding.csv")
    X = {}
    for ref, s in TAMBAHAN:
        f = out / f"{ref}_{s:g}_tujuan.csv"
        R.execute(scs, ["RP2"], SEEDS, f, over={"replan": {"s_rejoin_ref": ref, "s_rejoin_min": s, "rejoin_ke_tujuan": True}}, **kw)
        X[f"{ref} {s:g} m + tujuan"] = pd.read_csv(f)
    t = pd.DataFrame([ringkas(d, k) for k, d in D.items()] + [ringkas(b[b.method == m], m) for m in ("RP0", "RP1")])
    x = pd.DataFrame([ringkas(d, k) for k, d in X.items()])
    x.round(3).to_csv(out / "ringkas_tambahan.csv", index=False)
    c = t[t.varian.str.startswith("akhir") & (t["instans tanpa HOLD"] >= int(t.loc[t.varian == "awal 10 m", "instans tanpa HOLD"].iloc[0]))]
    pilih = None if c.empty else c[c["mundur (%)"] <= c["mundur (%)"].min() + 5].iloc[0].varian
    t["dipilih"] = t.varian == pilih
    t.round(3).to_csv(out / "ringkas.csv", index=False)
    # uji berpasangan terhadap "awal 10 m": laju mundur per instans (instans tanpa HOLD di keduanya)
    rate = {k: (d[d.status_rep == "OK"].ganti_mode > 0).groupby(d[d.status_rep == "OK"].id).mean() for k, d in D.items()}
    rows = []
    for k in D:
        q = pd.concat([rate["awal 10 m"], rate[k]], axis=1, keys=["a", "b"]).dropna()
        rows.append({"varian": k, "n": len(q), "lebih jarang mundur": int((q.b < q.a).sum()), "lebih sering": int((q.b > q.a).sum()),
                     "p": T.wilcoxon(q.b, q.a) if k != "awal 10 m" else float("nan")})
    u = pd.DataFrame(rows)
    u.loc[u.varian.str.startswith("akhir"), "p_holm"] = T.holm(u[u.varian.str.startswith("akhir")].p)
    u.round(4).to_csv(out / "uji_mundur.csv", index=False)
    # uji tambahan (eksploratif, setelah hasil terlihat): median seed per instans, instans tanpa HOLD di keduanya
    def med(d):
        ok = d[d.status_rep == "OK"].assign(mundur=lambda q: (q.ganti_mode > 0).astype(float))
        g = ok.groupby("id")
        return g[["tambah_panjang", "dev_lateral", "pct_ganti", "henti", "J_smooth", "t_rep"]].median().join(g.mundur.mean())
    U = {"awal 10 m": med(D["awal 10 m"]), "akhir 5.14 m": med(D["akhir 5.14 m"]), "RP0": med(b[b.method == "RP0"]), "RP1": med(b[b.method == "RP1"])}
    x6, rows = med(X["akhir 6 m + tujuan"]), []
    for lawan, y in U.items():
        i = x6.index.intersection(y.index)
        fam = [{"lawan": lawan, "metrik": m, "n": len(i), "median akhir 6 m + tujuan": x6.loc[i, m].median(), "median lawan": y.loc[i, m].median(),
                "rerata akhir 6 m + tujuan": x6.loc[i, m].mean(), "rerata lawan": y.loc[i, m].mean(),
                "p": T.wilcoxon(x6.loc[i, m], y.loc[i, m])} for m in x6.columns]
        for r, h in zip(fam, T.holm([r["p"] for r in fam])):
            r["p_holm"] = h
        rows += fam
    v = pd.DataFrame(rows)
    v.round(4).to_csv(out / "uji_tambahan.csv", index=False)
    print(v.round(4).to_string(), "\n")
    print(t.round(3).T.to_string(), "\n\n", u.round(4).to_string(), "\nterpilih:", pilih, "\n\ntambahan:\n", x.round(3).T.to_string())
    print(pd.concat([d.assign(v=k) for k, d in D.items()]).query("status_rep == 'HOLD'").groupby(["v", "group", "action"]).size().to_string())


if __name__ == "__main__":
    main()
