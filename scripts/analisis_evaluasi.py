"""Tabel analisis Subbab 3.3 dari hasil_evaluasi/{global,replan,sensitivitas}. Definisi ditulis sebelum data evaluasi ada.

    python -m scripts.analisis_evaluasi --root hasil_evaluasi
Keluaran: <root>/tabel/*.csv dan <root>/tabel/tabel.md.
"""
import argparse
import math
from pathlib import Path

import numpy as np
import pandas as pd

from hapso.experiments import stats as T
from hapso.experiments.runner import params

GM = ["B0", "B1", "B2", "B3", "P"]
LM = ["RP0", "RP1", "RP2"]
# metrik: (label, arah baik)
QUAL = {"J": ("J", -1), "panjang": ("Panjang (m)", -1), "d_min": ("Clearance min d_k (m)", 1),
        "d_rata": ("Clearance rata-rata (m)", 1), "J_smooth": ("J_smooth (1/m³)", -1),
        "J_steer": ("J_steering (rad²/m)", -1), "kappa_maks": ("κ maks (1/m)", -1), "ganti_mode": ("Ganti mode", -1),
        "henti": ("Tanda henti", -1), "t_global": ("t_global (s)", -1)}
REP = {"t_rep": ("t_rep (s)", -1), "dev_lateral": ("Deviasi lateral maks (m)", -1), "pct_ganti": ("% jalur diganti", -1),
       "tambah_panjang": ("Tambahan panjang (m)", -1), "J_smooth": ("J_smooth (1/m³)", -1),
       "ganti_mode": ("Ganti mode", -1), "henti": ("Tanda henti", -1)}


def num(v, n=3):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "–"
    return f"{v:.{n}f}".replace(".", ",")


def pval(p):
    return "–" if not np.isfinite(p) else ("< 0,001" if p < 0.001 else num(p, 3))


def md(df, title, note=""):
    cols = list(df.columns)
    out = [f"### {title}", "", "| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    out += ["| " + " | ".join(str(v) for v in r) + " |" for r in df.itertuples(index=False)]
    return "\n".join(out + (["", note] if note else []) + [""])


def groups(d):
    return [(g, d[d.group == g]) for g in sorted(d.group.unique())] + [("Semua", d)]


def per_instance(d, metrics):
    """Median antar seed yang berhasil, per instans dan metode."""
    return d.groupby(["group", "id", "method"])[list(metrics)].median()


def compare(d, metrics, prop, bases):
    """Uji berpasangan prop vs bases per kelompok; Holm per (kelompok, metrik)."""
    rows = []
    M = per_instance(d, metrics).reset_index()
    for g, _ in groups(d):
        S = M if g == "Semua" else M[M.group == g]
        for c, (lab, sign) in metrics.items():
            W = S.pivot(index="id", columns="method", values=c)
            fam = []
            for b in bases:
                q = W[[prop, b]].dropna() if {prop, b} <= set(W) else pd.DataFrame(columns=[prop, b])
                x, y = q[prop].to_numpy(float), q[b].to_numpy(float)
                fam.append({"kelompok": g, "metrik": lab, "lawan": b, "n": len(q),
                            "median_usulan": np.median(x) if len(q) else math.nan,
                            "median_lawan": np.median(y) if len(q) else math.nan,
                            "delta_m_pct": T.improvement(np.median(x), np.median(y)) if len(q) else math.nan,
                            "rank_biserial": T.rank_biserial(x, y) * (1 if sign < 0 else -1) if len(q) else math.nan,
                            "p": T.wilcoxon(x, y), "p_shapiro": T.shapiro(x - y) if len(q) else math.nan})
            for r, h in zip(fam, T.holm([r["p"] for r in fam])):
                r["p_holm"] = h
                r["hasil"] = ("–" if not np.isfinite(h) else "tidak signifikan" if h >= 0.05 else
                              "usulan lebih baik" if r["rank_biserial"] > 0 else "usulan lebih buruk")
            rows += fam
    return pd.DataFrame(rows)


def success(d, col, prop, bases, stoch):
    """McNemar per instans: berhasil bila lolos >= 15/30 seed (deterministik: 1/1)."""
    S = d.groupby(["group", "id", "method"])[col].mean().unstack() >= 0.5
    rows = []
    for g in [*sorted(d.group.unique()), "Semua"]:
        q = S if g == "Semua" else S.loc[g]
        fam = []
        for b in bases:
            p, n10, n01 = T.mcnemar(q[prop], q[b])
            fam.append({"kelompok": g, "lawan": b, "n": len(q), "berhasil_usulan": int(q[prop].sum()),
                        "berhasil_lawan": int(q[b].sum()), "hanya_usulan": n10, "hanya_lawan": n01, "p": p})
        for r, h in zip(fam, T.holm([r["p"] for r in fam])):
            r["p_holm"] = h
        rows += fam
    return pd.DataFrame(rows)


def global_tables(d, out):
    parts = []
    d["ok"] = d.status == "OK"
    d["var"] = d.group + " " + d.variation
    # 1. SR
    rows = []
    for v, q in list(d.groupby("var")) + [("Semua G", d)]:
        r = {"Skenario": v, "n": q.id.nunique()}
        for m in GM:
            s = q[q.method == m]
            r[m] = f"{100 * s.ok.mean():.0f}%"
        for m in ("B1", "B3", "P"):
            s = q[(q.method == m) & q.ok]
            r[f"cadangan P₀ {m}"] = f"{100 * s.failsafe.astype(str).eq('True').mean():.0f}%" if len(s) else "–"
        rows.append(r)
    sr = pd.DataFrame(rows)
    sr.to_csv(out / "1_sr_global.csv", index=False)
    parts.append(md(sr, "Tabel 1. Tingkat keberhasilan (SR) perencanaan global",
                    "SR = run dengan jalur lolos validator / semua run. B0, B1, B3, dan P selalu punya SR sama karena memakai P₀ yang "
                    "sama dan P₀ menjadi cadangan. Cadangan P₀ = persen run berhasil yang mengirim P₀ "
                    "karena jalur optimasinya ditolak."))
    # 2. kualitas
    M = per_instance(d[d.ok], QUAL)
    rows = []
    for g in [*sorted(d.group.unique()), "Semua"]:
        q = M if g == "Semua" else M.loc[[g]]
        for m in GM:
            s = q[q.index.get_level_values("method") == m]
            r = {"Kelompok": g, "Metode": m, "n": len(s)}
            for c, (lab, _) in QUAL.items():
                e = T.describe(s[c])
                r[lab] = f"{num(e['median'])} [{num(e['q1'])}–{num(e['q3'])}]" if e["n"] else "–"
            rows.append(r)
    pd.DataFrame(rows).to_csv(out / "2_kualitas_global.csv", index=False)
    # pasangan lengkap B0, B1, B3, P (instans sama) agar median antar metode sebanding
    W = M["J"].unstack()
    ids = W[["B0", "B1", "B3", "P"]].dropna().index
    rows = []
    for g in [*sorted(d.group.unique()), "Semua"]:
        for m in ("B0", "B1", "B3", "P"):
            s = M.reset_index()
            s = s[(s.method == m) & pd.MultiIndex.from_frame(s[["group", "id"]]).isin(ids)]
            s = s if g == "Semua" else s[s.group == g]
            rows.append({"Kelompok": g, "Metode": m, "n": len(s),
                         **{lab: num(float(s[c].median()), 2 if c in ("panjang", "t_global") else 3)
                            for c, (lab, _) in QUAL.items()}})
    q2 = pd.DataFrame(rows)
    q2.to_csv(out / "2b_kualitas_instans_sama.csv", index=False)
    parts.append(md(q2, "Tabel 2. Kualitas jalur global (median antar instans yang berhasil di B0, B1, B3, dan P)",
                    "Median 30 seed per instans, lalu median antar instans. IQR ada di `2_kualitas_global.csv`. B2 tidak dimuat karena "
                    "SR-nya jauh lebih rendah (Tabel 1). d_k memakai tiga lingkaran dan lebih ketat daripada poligon; batas "
                    "0,3 m diperiksa validator dengan poligon."))
    # 3. uji
    C = compare(d[d.ok], QUAL, "P", ["B0", "B1", "B2", "B3"])
    C.to_csv(out / "3_uji_global.csv", index=False)
    s = C[C.kelompok.eq("Semua") | C.metrik.eq("J")]
    parts.append(md(fmt(s), "Tabel 3. Uji Wilcoxon berpasangan P vs pembanding (p terkoreksi Holm)",
                    "Δm = (m_B − m_P)/m_B (Pers. 3.7); positif berarti nilai P lebih kecil. r = rank-biserial, positif berarti P "
                    "lebih baik sesuai arah metrik. Semua kelompok × metrik ada di `3_uji_global.csv`."))
    X = success(d, "ok", "P", ["B0", "B1", "B2", "B3"], True)
    X.to_csv(out / "4_mcnemar_global.csv", index=False)
    parts.append(md(fmt_mc(X[X.kelompok == "Semua"]), "Tabel 4. McNemar SR per instans (berhasil bila ≥ 15/30 seed), P vs pembanding"))
    # 5. waktu
    rows = []
    for g, q in groups(d):
        for m in GM:
            s = q[(q.method == m) & q.ok]
            if len(s):
                rows.append({"Kelompok": g, "Metode": m, "run": len(s), "median (s)": num(s.t_global.median(), 2),
                             "p95 (s)": num(np.percentile(s.t_global, 95), 2), "maks (s)": num(s.t_global.max(), 2),
                             "t_pasca median (s)": num(s.t_post.median(), 2),
                             "ekspansi median": f"{s.expansions.median():.0f}",
                             "iterasi PSO median": f"{s.iter_pso.median():.0f}" if m in ("B2", "B3", "P") else "–",
                             "deviasi P_s–P₀ median (m)": num(s.dev_ps_p0.median(), 2) if m in ("B3", "P") else "–"})
    t = pd.DataFrame(rows)
    t.to_csv(out / "5_waktu_global.csv", index=False)
    parts.append(md(t[t.Kelompok.isin(["G5", "Semua"])], "Tabel 5. Waktu perencanaan global (run berhasil)",
                    "Semua kelompok ada di `5_waktu_global.csv`."))
    # 5b. sebab kandidat optimasi ditolak
    rows = []
    for m in ("B1", "B2", "B3", "P"):
        s = d[(d.method == m) & (d.search_ok.astype(str) == "True")]
        v = s.viol_cand.fillna("")
        rows.append({"Metode": m, "kandidat": len(s), "lolos": f"{100 * (v == '').mean():.0f}%",
                     **{lab: f"{100 * v.str.contains(k).mean():.0f}%" for k, lab in
                        (("kappa", "κ > κ_max"), ("steer_rate", "laju kemudi"), ("wheel_speed", "kecepatan roda"),
                         ("clearance", "clearance < 0,3 m"))}})
    v = pd.DataFrame(rows)
    v.to_csv(out / "5b_penolakan.csv", index=False)
    parts.append(md(v, "Tabel 6. Hasil validator pada kandidat optimasi (sebelum cadangan P₀)",
                    "Satu kandidat bisa melanggar lebih dari satu kendala."))
    # tambahan (ditulis setelah hasil global terlihat): beda P dan B3 di luar J jalur terkirim
    q = d[d.method.isin(["P", "B3"]) & d.ok].copy()
    q["lolos"] = q.viol_cand.fillna("").eq("").astype(float) * 100
    rows = []
    for c, lab, agg in (("lolos", "Kandidat PSO lolos validator (%)", "mean"), ("J_cand", "J kandidat PSO, lolos atau tidak", "median"),
                        ("t_post", "Waktu PSO + validasi (s)", "median"), ("iter_pso", "Iterasi PSO", "median")):
        W = q.groupby(["id", "method"])[c].agg(agg).unstack().dropna()
        f = (lambda v: f"{v.mean():.1f}".replace(".", ",")) if agg == "mean" else (lambda v: num(float(v.median())))
        rows.append({"Ukuran": lab, "n": len(W), "P": f(W.P), "B3": f(W.B3), "median rasio P/B3": num(float((W.P / W.B3).median()), 2),
                     "p (tanpa koreksi)": pval(T.wilcoxon(W.P, W.B3))})
    x = pd.DataFrame(rows)
    x.to_csv(out / "6_tambahan_P_vs_B3.csv", index=False)
    parts.append(md(x, "Tabel 6b. Tambahan (eksploratif): P vs B3 per instans",
                    "Analisis ini tidak direncanakan; dibuat setelah hasil global terlihat, jadi p hanya indikatif."))
    return parts, C


def fmt(C):
    return pd.DataFrame({"Kelompok": C.kelompok, "Metrik": C.metrik, "Lawan": C.lawan, "n": C.n,
                         "Median usulan": C.median_usulan.map(num), "Median lawan": C.median_lawan.map(num),
                         "Δm (%)": C.delta_m_pct.map(lambda v: num(v, 1)), "r": C.rank_biserial.map(lambda v: num(v, 2)),
                         "p Holm": C.p_holm.map(pval), "Kesimpulan": C.hasil})


def fmt_mc(X):
    return pd.DataFrame({"Kelompok": X.kelompok, "Lawan": X.lawan, "n": X.n, "Berhasil usulan": X.berhasil_usulan,
                         "Berhasil lawan": X.berhasil_lawan, "Hanya usulan": X.hanya_usulan, "Hanya lawan": X.hanya_lawan,
                         "p Holm": X.p_holm.map(pval)})


def local_tables(d, out, P):
    parts = []
    d["var"] = d.group + " " + d.variation
    d["ok_rep"] = d.status_rep == "OK"
    safe = d.aman_berhenti.astype(str).eq("True")
    # L5: berhasil = HOLD dipertahankan, berhenti aman, tidak ada jalur dikirim
    l5 = (d.status_akhir == "HOLD") & safe & d.d_min_poly.isna()
    d["ok_akhir"] = np.where(d.group == "L5", l5, d.status_akhir == "OK")
    rows = []
    for v, q in list(d.groupby("var", sort=False)) + [("Semua kecuali L5", d[d.group != "L5"])]:
        for m in LM:
            s = q[q.method == m]
            t = s.t_rep.dropna()
            rows.append({"Skenario": v, "Strategi": m, "run": len(s), "SR tanpa HOLD": f"{100 * s.ok_rep.mean():.0f}%",
                         "HOLD": f"{100 * s.hold.astype(str).eq('True').mean():.0f}%",
                         "SR akhir (setelah R8)": f"{100 * s.ok_akhir.mean():.0f}%",
                         "t_rep median (s)": num(t.median(), 3), "t_rep p95 (s)": num(np.percentile(t, 95), 3),
                         "t_rep maks (s)": num(t.max(), 3), "PSO dipakai": f"{100 * s.used_pso.astype(str).eq('True').mean():.0f}%",
                         "t pulih median (s)": num(float(s.t_pulih.median()), 1)})
    r = pd.DataFrame(rows).sort_values("Skenario", key=lambda c: c.map(lambda x: ("Z" if x.startswith("Semua") else x[:2],
                                       float(x.split()[1]) if x.startswith("L1") else 0)), kind="stable")
    r.to_csv(out / "7_replan.csv", index=False)
    parts.append(md(r, "Tabel 7. Perencanaan ulang per skenario",
                    "SR tanpa HOLD = semua kejadian selesai lewat R1–R6. L5: SR akhir = HOLD dipertahankan dan tidak ada jalur dikirim. "
                    "t pulih = latensi + pengereman + R8, hanya run yang pulih."))
    # kualitas perbaikan (kejadian yang menghasilkan jalur tanpa HOLD)
    k = d[d.ok_rep & d.dev_lateral.notna()]
    rows = []
    for g, q in groups(k):
        for m in LM:
            s = q[q.method == m]
            if len(s):
                M = s.groupby("id")[["dev_lateral", "pct_ganti", "galat_pos", "galat_heading_deg", "tambah_panjang",
                                     "ganti_mode", "henti", "J_smooth"]].median()
                rows.append({"Kelompok": g, "Strategi": m, "instans": len(M),
                             "Deviasi lateral maks (m)": num(M.dev_lateral.median(), 2),
                             "% jalur diganti": num(M.pct_ganti.median(), 1),
                             "Galat sambungan posisi maks (m)": num(s.galat_pos.max(), 3),
                             "Galat sambungan heading maks (°)": num(s.galat_heading_deg.max(), 2),
                             "Tambahan panjang (m)": num(M.tambah_panjang.median(), 2),
                             "Run dengan mundur": f"{100 * (s.ganti_mode > 0).mean():.0f}%",
                             "Tanda henti": num(M.henti.median(), 1), "J_smooth": num(M.J_smooth.median(), 2)})
    q = pd.DataFrame(rows)
    q.to_csv(out / "8_kualitas_replan.csv", index=False)
    parts.append(md(q, "Tabel 8. Kualitas jalur hasil perencanaan ulang (tanpa HOLD)"))
    C = compare(k, REP, "RP2", ["RP0", "RP1"])
    C.to_csv(out / "9_uji_replan.csv", index=False)
    parts.append(md(fmt(C[C.kelompok == "Semua"]), "Tabel 9. Uji Wilcoxon berpasangan RP2 vs RP0 dan RP1 (gabungan, p Holm)",
                    "Per kelompok ada di `9_uji_replan.csv`."))
    X = pd.concat([success(d[d.group != "L5"], "ok_rep", "RP2", ["RP0", "RP1"], True).assign(ukuran="tanpa HOLD"),
                   success(d[d.group != "L5"], "ok_akhir", "RP2", ["RP0", "RP1"], True).assign(ukuran="akhir")])
    X.to_csv(out / "10_mcnemar_replan.csv", index=False)
    F = fmt_mc(X[X.kelompok == "Semua"])
    F.insert(0, "SR", X[X.kelompok == "Semua"].ukuran)
    parts.append(md(F, "Tabel 10. McNemar SR perencanaan ulang RP2 vs RP0 dan RP1 (L1–L4)"))
    return parts


def sensitivity(root, out):
    fs = sorted((root / "sensitivitas").glob("*.csv"))
    if not fs:
        return []
    D = {f.stem: pd.read_csv(f) for f in fs}
    base = D["dasar"]
    mb = base[base.status == "OK"].groupby("id")[["J", "panjang", "t_global", "J_smooth", "d_rata"]].median()
    order = ["dasar", "r_m_0p1", "r_m_0p4", "N_p_20", "N_p_80", "K_max_30", "K_max_120", "m_max_4", "m_max_16", "W1", "W2",
             "W3", "eps_0p1x", "eps_10x"]
    rows = []
    for k in [o for o in order if o in D]:
        d = D[k]
        o = d[d.status == "OK"]
        m = o.groupby("id")[["J", "panjang", "t_global", "J_smooth", "d_rata"]].median()
        ids = m.index.intersection(mb.index)
        comp = not (k.startswith(("W", "eps", "r_m")))
        row = {"Faktor": k.replace("0p", "0,").replace("_", " "), "run": len(d), "SR": f"{100 * len(o) / len(d):.0f}%",
               "Cadangan P₀": f"{100 * o.failsafe.astype(str).eq('True').mean():.0f}%" if len(o) else "–", "pasangan": len(ids)}
        for c, lab in (("panjang", "Panjang"), ("J_smooth", "J_smooth"), ("d_rata", "Clearance rata-rata"), ("t_global", "t_global")):
            row[f"Δ {lab} (%)"] = num(float(((m.loc[ids, c] / mb.loc[ids, c] - 1) * 100).median()), 1)
        row["Δ J (%)"] = num(float(((m.loc[ids, "J"] / mb.loc[ids, "J"] - 1) * 100).median()), 2) if comp else "tidak sebanding"
        row["p J (Wilcoxon)"] = pval(T.wilcoxon(m.loc[ids, "J"], mb.loc[ids, "J"])) if comp and k != "dasar" else "–"
        rows.append(row)
    t = pd.DataFrame(rows)
    t.to_csv(out / "11_sensitivitas.csv", index=False)
    return [md(t, "Tabel 11. Sensitivitas satu faktor (metode P, set tuning)",
               "Δ = median selisih relatif berpasangan terhadap konfigurasi dasar. J tidak sebanding antar bobot, ε, dan r_m karena "
               "bobot atau P₀ penormalnya berubah.")]


def criteria(d, L, C, P, out):
    s = d[d.ok]
    sent = L[L.d_min_poly.notna()]
    c3 = C[(C.kelompok == "Semua") & (C.metrik == "J")].set_index("lawan")
    r2 = L[(L.method == "RP2")]
    p95 = np.percentile(r2.t_rep.dropna(), 95)
    act = r2[~r2.variation.eq("5 m") & ~r2.group.isin(["L4", "L5"])]          # run yang benar-benar menghitung perbaikan
    p95a, p95l3 = (float(np.percentile(x.t_rep.dropna(), 95)) for x in (act, r2[r2.group == "L3"]))
    aud = pd.concat([s.audit_d_min.dropna(), sent.audit_d_min.dropna()])
    dmin = min(s.d_min_poly.replace(np.inf, np.nan).min(), sent.d_min_poly.replace(np.inf, np.nan).min())
    bad5 = int((~sent.valid.astype(str).eq("True")).sum())
    l5sent = int(L[(L.group == "L5")].d_min_poly.notna().sum())
    ok3 = all(c3.loc[b, "p_holm"] < 0.05 and c3.loc[b, "median_usulan"] < c3.loc[b, "median_lawan"] for b in ("B0", "B1"))
    kin = int(s.n_viol_kin.sum() + sent.n_viol_kin.sum())
    R = [("1. Nol pelanggaran kinematika", f"{kin} pelanggaran pada {len(s) + len(sent)} run yang mengirim jalur", kin == 0),
         ("2. d_min ≥ 0,3 m pada semua jalur terkirim", f"minimum {num(dmin, 4)} m; audit terpisah semua sampel ({len(aud)} jalur) minimum "
          f"{num(float(aud.min()), 4)} m", dmin >= P.env.d_margin and aud.min() >= P.env.d_margin - 1e-6),
         ("3. Median J P < B0 dan B1, p < 0,05 (Holm)", "; ".join(
             f"{num(c3.loc[b, 'median_usulan'])} vs {b} {num(c3.loc[b, 'median_lawan'])} (p {pval(c3.loc[b, 'p_holm'])})"
             for b in ("B0", "B1")), ok3),
         ("4. p95 t_rep ≤ 1,0 s (RP2)", f"p95 {num(float(p95))} s, maks {num(float(r2.t_rep.max()))} s di container (semua run). Tanpa HOLD instan "
          f"(L1 10/15 m, L2, L3): p95 {num(p95a)} s; L3 saja: {num(p95l3)} s. Belum diukur di laptop pengendali", p95 <= P.replan.t_bud if max(p95a, p95) <= P.replan.t_bud or p95 > P.replan.t_bud else
          "terpenuhi pada semua run; TIDAK bila HOLD instan dikeluarkan"),
         ("5. Tidak mengirim jalur yang belum lolos validator", f"{bad5} dari {len(sent)} run; L5: {l5sent} jalur dikirim",
          bad5 == 0 and l5sent == 0)]
    t = pd.DataFrame([{"Kriteria": a, "Hasil": b, "Status": c if isinstance(c, str) else "terpenuhi" if c else "TIDAK terpenuhi"}
                      for a, b, c in R])
    t.to_csv(out / "0_kriteria.csv", index=False)
    return md(t, "Tabel 0. Kriteria keberhasilan perencana")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="hasil_evaluasi")
    root = Path(ap.parse_args().root)
    out = root / "tabel"
    out.mkdir(parents=True, exist_ok=True)
    P = params()
    d = pd.read_csv(root / "global" / "runs.csv", low_memory=False)
    L = pd.read_csv(root / "replan" / "runs.csv", low_memory=False)
    for x in (d, L):
        assert not x.duplicated(["id", "method", "seed"]).any()
    print("run global", len(d), "run lokal", len(L), "total", len(d) + len(L))
    g, C = global_tables(d, out)
    l = local_tables(L, out, P)
    text = "\n".join([criteria(d, L, C, P, out), *g, *l, *sensitivity(root, out)])
    (out / "tabel.md").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
