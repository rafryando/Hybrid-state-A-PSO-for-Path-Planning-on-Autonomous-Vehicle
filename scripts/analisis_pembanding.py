"""Tabel perbandingan P dengan B4 (A*-PSO dasar) dan B5 (Field D* + DWA), serta RP2 dengan RP3. Definisi ditulis sebelum data evaluasi ada.

    python -m scripts.analisis_pembanding
B0-B3 dan P: 30 seed dari hasil_evaluasi/global/runs.csv. RP0-RP2: hasil_evaluasi/replan_sr10 + uji_baru. Pembanding baru:
hasil_evaluasi/pembanding/{global,replan,waktu_global}.csv. Keluaran: hasil_evaluasi/pembanding/tabel/.
"""
from pathlib import Path

import numpy as np
import pandas as pd

from hapso.experiments import stats as T
from scripts.analisis_evaluasi import QUAL, REP, compare, fmt, fmt_mc, groups, md, num, per_instance, pval, success

H = Path("hasil_evaluasi")
R0 = H / "pembanding"
GM = ["B0", "B1", "B2", "B3", "B4", "B5", "P"]
LM = ["RP0", "RP1", "RP2", "RP2-B", "RP3"]
GEO = {k: v for k, v in QUAL.items() if k != "t_global"}                      # waktu dianalisis dari waktu_global.csv


def truthy(s):
    return s.astype(str).eq("True")


def load_global(root=R0):
    d = pd.concat([pd.read_csv(H / "global/runs.csv"), pd.read_csv(root / "global.csv")], ignore_index=True)
    d["ok"] = d.status == "OK"
    d["var"] = d.group + " " + d.variation
    d["mundur"] = d.ganti_mode > 0
    return d


def load_replan(root=R0):
    a, b = pd.read_csv(H / "replan_sr10/runs.csv").assign(set="evaluasi"), pd.read_csv(H / "uji_baru/runs.csv").assign(set="baru")
    b["method"] = b.method.replace({"RP2-10": "RP2"})
    c = pd.read_csv(root / "replan.csv")
    c = c[c.method == "RP3"].assign(set=np.where(c[c.method == "RP3"].id.str.startswith("baru-"), "baru", "evaluasi"))
    d = pd.concat([a, b[b.method.isin(LM)], c], ignore_index=True)
    d["ok_rep"] = d.status_rep == "OK"
    l5 = (d.status_akhir == "HOLD") & truthy(d.aman_berhenti) & d.d_min_poly.isna()
    d["ok_akhir"] = np.where(d.group == "L5", l5, d.status_akhir == "OK")
    d["mundur"] = np.where(d.ganti_mode.notna(), d.ganti_mode > 0, np.nan)
    return d


def global_tables(d, w, out):
    parts, rows = [], []
    for v, q in list(d.groupby("var")) + [("Semua G", d)]:
        rows.append({"Skenario": v, "n": q.id.nunique(), **{m: f"{100 * q[q.method == m].ok.mean():.0f}%" for m in GM}})
    t = pd.DataFrame(rows)
    t.to_csv(out / "1_sr.csv", index=False)
    parts.append(md(t, "Tabel 1. SR perencanaan global",
                    "SR = run dengan jalur lolos validator / semua run. B0, B1, B3, P punya cadangan P₀ yang sama; B2, B4, B5 tidak punya cadangan."))
    X = success(d, "ok", "P", ["B4", "B5"], True)
    X.to_csv(out / "2_mcnemar.csv", index=False)
    parts.append(md(fmt_mc(X), "Tabel 2. McNemar SR per instans, P vs B4 dan B5"))
    # 3. kualitas pada instans yang berhasil di B0, B1, B3, B5, P (B2/B4 terlalu sedikit)
    ok, use = d[d.ok], ["B0", "B1", "B3", "B5", "P"]
    M = per_instance(ok, GEO)
    W = M["J"].unstack()[use].dropna()
    rows = []
    for g in [*sorted(W.index.get_level_values(0).unique()), "Semua"]:
        for m in use:
            s = M.reset_index()
            s = s[(s.method == m) & pd.MultiIndex.from_frame(s[["group", "id"]]).isin(W.index)]
            s = s if g == "Semua" else s[s.group == g]
            r = ok[(ok.method == m) & ok.id.isin(s.id)]
            rows.append({"Kelompok": g, "Metode": m, "n": len(s), **{lab: num(float(s[c].median()), 2 if c == "panjang" else 3)
                         for c, (lab, _) in GEO.items()}, "run dengan mundur": f"{100 * r.mundur.mean():.0f}%"})
    t = pd.DataFrame(rows)
    t.to_csv(out / "3_kualitas_instans_sama.csv", index=False)
    parts.append(md(t[t.Kelompok.isin(["Semua"])], "Tabel 3. Kualitas jalur, instans yang berhasil di B0, B1, B3, B5, dan P",
                    "Median 30 seed per instans lalu median antar instans. Per kelompok: `3_kualitas_instans_sama.csv`."))
    C = compare(ok, GEO, "P", ["B4", "B5"])
    C.to_csv(out / "4_uji.csv", index=False)
    parts.append(md(fmt(C[C.kelompok.eq("Semua")]), "Tabel 4. Uji Wilcoxon berpasangan P vs B4 dan B5 (p Holm)",
                    "Hanya instans yang berhasil di kedua metode; untuk B4 itu bagian kecil dan mudah, jadi hasilnya bersyarat."))
    # 5. faktorial 2x2: depan (A* / Hybrid A*) x PSO (standar / SIW+SOBL), dilihat dari kandidat PSO sendiri
    c = d[d.method.isin(["B4", "B2", "B3", "P"])].copy()
    # B2/B4 tanpa cadangan: status OK; B3/P: kandidat G lolos (J_cand hanya ada bila P0 ada)
    c["lolos"] = np.where(c.method.isin(["B2", "B4"]), c.ok, c.viol_cand.fillna("").eq("") & truthy(c.search_ok) & c.J_cand.notna())
    c["lolos"] = c.lolos.astype(float)
    F = c.groupby(["group", "id", "method"]).lolos.mean().unstack().reset_index()
    rows = []
    for g, q in groups(F):
        e = {"Kelompok": g, "n": len(q), **{f"{lab} ({m})": f"{100 * q[m].mean():.1f}%".replace(".", ",") for m, lab in
             (("B4", "A* + PSO standar"), ("B2", "A* + SIW/SOBL"), ("B3", "Hybrid A* + PSO standar"), ("P", "Hybrid A* + SIW/SOBL"))}}
        fr, ps = ((q.B3 + q.P) - (q.B4 + q.B2)) / 2, ((q.B2 + q.P) - (q.B4 + q.B3)) / 2
        e.update({"efek Hybrid A* (poin)": num(100 * fr.mean(), 1), "p depan": pval(T.wilcoxon(q.B3 + q.P, q.B4 + q.B2)),
                  "efek SIW/SOBL (poin)": num(100 * ps.mean(), 1), "p PSO": pval(T.wilcoxon(q.B2 + q.P, q.B4 + q.B3))})
        rows.append(e)
    t = pd.DataFrame(rows)
    t.to_csv(out / "5_faktorial.csv", index=False)
    parts.append(md(t, "Tabel 5. Faktorial 2×2: kandidat PSO yang lolos validator tanpa cadangan P₀",
                    "Efek = selisih rata-rata antar taraf faktor (poin persen); p Wilcoxon per instans tanpa koreksi antar kelompok. Faktor depan "
                    "tidak murni: B2/B4 juga memakai partikel (dx, dy) dan fungsi waktu gerak, B3/P memakai geseran normal dan J."))
    # 6. sebab gagal
    b4 = d[d.method.isin(["B2", "B4"])]
    rows = [{"Metode": m, "run": len(s), "lolos": f"{100 * s.ok.mean():.0f}%", **{lab: f"{100 * s.viol_cand.fillna('').str.contains(k).mean():.0f}%"
             for k, lab in (("kappa", "κ > κ_max"), ("steer_rate", "laju kemudi"), ("clearance", "clearance < 0,3 m"))},
             "hanya clearance": f"{100 * s.viol_cand.fillna('').eq('clearance').mean():.0f}%"} for m, s in b4.groupby("method")]
    t = pd.DataFrame(rows)
    t.to_csv(out / "6a_penolakan.csv", index=False)
    parts.append(md(t, "Tabel 6a. Alasan penolakan keluarga A*-PSO"))
    s = d[d.method == "B5"]
    t = pd.crosstab(s["group"], s.reason.where(~s.ok, "ok")).reset_index().rename(columns={"group": "Kelompok"})
    t.to_csv(out / "6b_alasan_b5.csv", index=False)
    parts.append(md(t, "Tabel 6b. Hasil B5 per kelompok (jumlah instans)"))
    rows = []
    for g, q in [(g, x) for g, x in groups(w) if g in ("G5", "Semua")]:
        for m in GM:
            s = q[(q.method == m) & (q.status == "OK")]
            if len(s):
                rows.append({"Kelompok": g, "Metode": m, "run": len(s), "t_global median (s)": num(s.t_global.median(), 2),
                             "p95 (s)": num(np.percentile(s.t_global, 95), 2), "maks (s)": num(s.t_global.max(), 2),
                             "pencarian median (s)": num(s.t_search.median(), 3)})
    t = pd.DataFrame(rows)
    t.to_csv(out / "7_waktu.csv", index=False)
    parts.append(md(t, "Tabel 7. Waktu perencanaan global (seed 0, semua metode berselang-seling pada beban yang sama, run berhasil)",
                    "B5: pencarian = Field D*, sisanya simulasi DWA seluruh rute."))
    f = R0 / "eksp_heading.csv"
    if f.exists():
        h = pd.read_csv(f)
        t = h.assign(ok=h.status == "OK").groupby(["group", "heading"]).ok.mean().unstack()
        t.loc["Semua"] = h.assign(ok=h.status == "OK").groupby("heading").ok.mean()
        t = (100 * t).round(0).astype(int).astype(str).add("%").reset_index().rename(columns={"group": "Kelompok"})
        t.to_csv(out / "6c_heading_b4.csv", index=False)
        parts.append(md(t, "Tabel 6c. Eksploratif: B4 dengan dan tanpa syarat heading awal/tujuan (seed 0)",
                        "bebas = heading ujung mengikuti arah ruas A* pertama/terakhir, jadi jalur tidak lagi memenuhi pose awal dan tujuan yang diminta."))
    return parts


def local_tables(d, w, out):
    parts, rows = [], []
    d["var"] = d.group + " " + d.variation.astype(str)
    for v, q in list(d.groupby("var")) + [("Semua kecuali L5", d[d.group != "L5"])]:
        for m in LM:
            s = q[q.method == m]
            if not len(s):
                continue
            k = s[s.ok_rep & s.dev_lateral.notna()]
            rows.append({"Skenario": v, "Strategi": m, "instans": s.id.nunique(), "tanpa HOLD": f"{100 * s.ok_rep.mean():.0f}%",
                         "SR akhir": f"{100 * s.ok_akhir.mean():.0f}%", "run dengan mundur": f"{100 * k.mundur.astype(float).mean():.0f}%" if len(k) else "–",
                         "% jalur diganti": num(k.pct_ganti.median(), 0) if len(k) else "–", "tanda henti": num(k.henti.median(), 1) if len(k) else "–"})
    t = pd.DataFrame(rows)
    t.to_csv(out / "8_replan.csv", index=False)
    parts.append(md(t, "Tabel 8. Perencanaan ulang per skenario (147 instans evaluasi + 126 instans baru)",
                    "RP2 = s_rejoin 10 m (default), RP2-B hanya ada di 126 instans baru. Mundur, % diganti, dan henti hanya untuk run tanpa HOLD yang mengganti jalur."))
    rows = []
    act = w[~((w.group == "L1") & (w.variation == "5 m")) & ~w.group.isin(["L4", "L5"])]
    for lab, q in (("L1 10/15 m, L2, L3", act), ("L4", w[w.group == "L4"]), ("L5", w[w.group == "L5"])):
        for m in ("RP0", "RP1", "RP2", "RP3"):
            s = q[q.method == m]
            rows.append({"Skenario": lab, "Strategi": m, "run": len(s), "t_rep median (s)": num(s.t_rep.median()), "p95 (s)": num(np.percentile(s.t_rep.dropna(), 95)),
                         "maks (s)": num(s.t_rep.max()), "Field D* saja, median (s)": num(s.t_fd.median()) if m == "RP3" else "–",
                         "Field D* saja, maks (s)": num(s.t_fd.max()) if m == "RP3" else "–"})
    t = pd.DataFrame(rows)
    t.to_csv(out / "9_waktu_replan.csv", index=False)
    parts.append(md(t, "Tabel 9. Waktu perencanaan ulang (seed 0, strategi berselang-seling pada beban yang sama)",
                    "t_rep RP3 mencakup simulasi DWA sampai tujuan dan validasi. Bila DWA dijalankan daring, perintah pertama siap setelah Field D* saja."))
    X = pd.concat([success(d[(d.group != "L5") & d.method.isin(["RP2", "RP3"])], c, "RP2", ["RP3"], True).assign(ukuran=u)
                   for c, u in (("ok_rep", "tanpa HOLD"), ("ok_akhir", "akhir"))])
    X.to_csv(out / "10_mcnemar_replan.csv", index=False)
    F = fmt_mc(X)
    F.insert(0, "SR", X.ukuran.to_numpy())
    parts.append(md(F, "Tabel 10. McNemar RP2 vs RP3 (L1–L4)"))
    m = {k: v for k, v in REP.items() if k != "t_rep"}
    k = d[d.ok_rep & d.dev_lateral.notna()]
    C = pd.concat([compare(k[k.method.isin(["RP2", "RP3"])], m, "RP2", ["RP3"]).assign(usulan="RP2"),
                   compare(k[(k.set == "baru") & k.method.isin(["RP2-B", "RP3"])], m, "RP2-B", ["RP3"]).assign(usulan="RP2-B")])
    C.to_csv(out / "11_uji_replan.csv", index=False)
    s = C[C.kelompok == "Semua"]
    F = fmt(s)
    F.insert(0, "Usulan", s.usulan.to_numpy())
    parts.append(md(F, "Tabel 11. Uji Wilcoxon berpasangan RP2 dan RP2-B vs RP3 (gabungan)"))
    return parts


def criteria(d, r, out):
    s, L = d[d.ok & d.method.isin(["B4", "B5"])], r[(r.method == "RP3") & r.d_min_poly.notna()]
    fin = pd.concat([s.d_min_poly, L.d_min_poly]).replace(np.inf, np.nan)
    aud = pd.concat([s.audit_d_min, L.audit_d_min]).dropna()
    t = pd.DataFrame([("Pelanggaran kinematika pada jalur terkirim", int(s.n_viol_kin.sum() + L.n_viol_kin.sum()), len(s) + len(L)),
                      ("Clearance poligon minimum menurut validator (m)", num(float(fin.min()), 4), int(fin.notna().sum())),
                      ("Clearance poligon minimum menurut audit terpisah (m)", num(float(aud.min()), 4), len(aud)),
                      ("Jalur terkirim di L5", int(r[(r.method == "RP3") & (r.group == "L5")].d_min_poly.notna().sum()), int(((r.method == "RP3") & (r.group == "L5")).sum()))],
                     columns=["Pemeriksaan", "Nilai", "dari"])
    t.to_csv(out / "0_pemeriksaan.csv", index=False)
    return [md(t, "Tabel 0. Pemeriksaan jalur B4, B5, dan RP3 yang dikirim")]


def main():
    out = R0 / "tabel"
    out.mkdir(parents=True, exist_ok=True)
    d, r, wg, wr = load_global(), load_replan(), pd.read_csv(R0 / "waktu_global.csv"), pd.read_csv(R0 / "replan.csv")
    old = pd.read_csv(H / "global/runs.csv")
    k = wg[wg.method.isin(["B0", "B1", "B2", "B3", "P"])].merge(old[old.seed == 0], on=["id", "method"], suffixes=("", "_lama"))
    same = int(((k.status == k.status_lama) & ((k.J == k.J_lama) | (k.J.isna() & k.J_lama.isna()))).sum())
    note = f"Pengulangan seed 0 untuk B0–B3 dan P: {same} dari {len(k)} run memberi status dan J yang sama persis dengan data lama."
    parts = criteria(d, r, out) + [note, ""] + global_tables(d, wg, out) + local_tables(r, wr, out)
    txt = "# Pembanding tambahan: A*-PSO dasar dan Field D* + DWA\n\n" + "\n".join(parts)
    (out / "tabel.md").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
