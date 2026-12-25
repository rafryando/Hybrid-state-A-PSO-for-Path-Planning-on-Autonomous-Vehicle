"""Evaluasi ulang L dengan s_rejoin 10 m: tabel RP0/RP1/RP2 baru dan RP2 10 m vs RP2 5.14 m (berpasangan).

    python -m scripts.run_experiments --fase replan --config evaluasi_sr10 --metode RP0 RP1 RP2 --sub replan_sr10 \\
        --cache out/eval_cache/runs --jobs 3
    python -m scripts.banding_s_rejoin
s_rejoin hanya dipakai RP2. RP0 dijalankan ulang sebagai kontrol waktu mesin; karena rasionya 0,83 (mesin lebih cepat),
RP1 juga dijalankan ulang. Definisi tabel ditulis sebelum data evaluasi ulang ada.
"""
import argparse
from pathlib import Path

import pandas as pd

from scripts.analisis_evaluasi import REP, compare, criteria, fmt, fmt_mc, local_tables, md, num, params, success
from scripts.grafik_evaluasi import ecdf, pct_bars

OLD, NEW = "RP2 5,14 m", "RP2 10 m"


def load(f):
    d = pd.read_csv(f, low_memory=False)
    assert not d.duplicated(["id", "method", "seed"]).any()
    return d


def pair(old, new, out):
    """RP2 lama vs baru: McNemar SR dan Wilcoxon per instans, plus persen run yang memuat mundur."""
    d = pd.concat([old[old.method == "RP2"].assign(method=OLD), new[new.method == "RP2"].assign(method=NEW)])
    d["ok_rep"] = d.status_rep == "OK"
    d["ok_akhir"] = d.status_akhir == "OK"
    rows = []
    for v, q in list(d.assign(var=d.group + " " + d.variation).groupby("var")) + [("Semua L1–L4", d[d.group != "L5"])]:
        r = {"Skenario": v}
        for m in (OLD, NEW):
            s = q[q.method == m]
            k = s[s.ok_rep]
            r[f"tanpa HOLD, {m}"] = f"{100 * s.ok_rep.mean():.0f}%"
            r[f"mundur, {m}"] = f"{100 * (k.ganti_mode > 0).mean():.0f}%" if len(k) else "–"
            r[f"t_rep p95 (s), {m}"] = num(float(s.t_rep.quantile(0.95)))
        rows.append(r)
    A = pd.DataFrame(rows)
    A.to_csv(out / "A_rp2_lama_vs_baru.csv", index=False)
    C = compare(d[d.ok_rep & d.dev_lateral.notna()], REP, NEW, [OLD])
    C.to_csv(out / "B_uji_rp2_lama_vs_baru.csv", index=False)
    X = pd.concat([success(d[d.group != "L5"], c, NEW, [OLD], True).assign(ukuran=u)
                   for c, u in (("ok_rep", "tanpa HOLD"), ("ok_akhir", "akhir"))])
    X.to_csv(out / "C_mcnemar_rp2_lama_vs_baru.csv", index=False)
    F = fmt_mc(X[X.kelompok == "Semua"])
    F.insert(0, "SR", X[X.kelompok == "Semua"].ukuran)
    return [md(A, "Tabel A. RP2 dengan s_rejoin 5,14 m dan 10 m", "mundur = persen perbaikan terkirim yang memuat ganti arah."),
            md(fmt(C[C.kelompok == "Semua"]), "Tabel B. Wilcoxon berpasangan RP2 10 m (usulan) vs 5,14 m (lawan), instans tanpa HOLD di keduanya",
               "t_rep tidak sebanding: kedua evaluasi dijalankan pada kecepatan mesin yang berbeda (lihat kontrol RP0)."),
            md(F, "Tabel C. McNemar SR per instans, RP2 10 m vs 5,14 m")]


def control(old, new):
    """Kontrol mesin: RP0 lama vs baru pada instans dan status sama."""
    a, b = (x[x.method == "RP0"].set_index("id") for x in (old, new))
    same = (a.status_rep == b.status_rep.reindex(a.index)).mean()
    ok = a.index[(a.status_rep == "OK")]
    r = b.t_rep.reindex(ok) / a.t_rep[ok]
    return (f"Kontrol RP0: status sama pada {100 * same:.0f}% dari {len(a)} instans; rasio t_rep baru/lama median "
            f"{num(float(r.median()))} (IQR {num(float(r.quantile(.25)))}–{num(float(r.quantile(.75)))}, n = {len(r)}).")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="hasil_evaluasi")
    root = Path(ap.parse_args().root)
    base = root / "replan_sr10"
    out, fig = base / "tabel", base / "grafik"
    out.mkdir(parents=True, exist_ok=True)
    fig.mkdir(exist_ok=True)
    old, new = load(root / "replan" / "runs.csv"), load(base / "runs.csv")
    assert set(new.method) == {"RP0", "RP1", "RP2"} and len(new) == len(old)
    L = new
    P = params("evaluasi_sr10")
    d = pd.read_csv(root / "global" / "runs.csv", low_memory=False)
    d["ok"] = d.status == "OK"
    C = pd.read_csv(root / "tabel" / "3_uji_global.csv")
    text = "\n".join([control(old, new), "", criteria(d, L, C, P, out), *pair(old, new, out), *local_tables(L, out, P)])
    (out / "tabel.md").write_text(text, encoding="utf-8")
    print(text)
    q = L[L.group != "L5"].assign(var=L.group + " " + L.variation)
    order = ["L1 5 m", "L1 10 m", "L1 15 m"] + sorted(v for v in q["var"].unique() if not v.startswith("L1"))
    pct_bars((q.status_rep == "OK").groupby([q["var"], q.method]).mean().to_dict(), order, ["RP0", "RP1", "RP2"], "RP2",
             "Perencanaan ulang selesai tanpa HOLD (s_rejoin 10 m)", "Run (%)", fig / "sr_replan.png")
    ecdf(L, P.replan.t_bud, fig / "t_rep.png")


if __name__ == "__main__":
    main()
