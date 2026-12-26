"""Evaluasi akhir L1-L5 dengan metode final. Rancangan terkunci: docs/rencana_evaluasi_akhir.md.

    python -m scripts.evaluasi_akhir --fase global     # pemeriksaan: perencanaan global identik dengan hasil_evaluasi/global
    python -m scripts.evaluasi_akhir --fase buat       # 147 instans baru (data/scenarios_akhir)
    python -m scripts.evaluasi_akhir --fase jalan      # 13.524 eksekusi, bisa dilanjutkan
    python -m scripts.evaluasi_akhir --fase r7         # ulangan L3-L5 setelah langkah R7 disamakan dengan naskah (runs_r7.csv)
    python -m scripts.evaluasi_akhir --fase analisis   # tabel, uji, status klaim, grafik (L3-L5 dari runs_r7.csv bila ada)
"""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from scripts.analisis_evaluasi import REP, compare, fmt, fmt_mc, md, num, pval, success

CFG = "final"
SEED_AKHIR = 20261228
FOLDER = S.ROOT / "data" / "scenarios_akhir"
AKTIF = [("L1", "10 m"), ("L1", "15 m"), ("L2", "koridor"), ("L3", "dua")]          # run yang menghitung perbaikan
VARIASI = [("L1", "5 m", 21), *((g, v, 21) for g, v in AKTIF), ("L4", "alternatif", 21), ("L5", "tertutup", 21)]
VARIAN = {"RP2N": ("RP2", {"replan": {"s_rejoin_ref": "awal", "s_rejoin_min": 3.0, "rejoin_ke_tujuan": True, "r8": "P", "r8_n_max": None}})}
LAWAN = ["RP0", "RP1", "RP2N", "RP3"]
METODE = ["RP2", *LAWAN]
NAMA = {"RP2": "RP2 final", "RP2N": "RP2 versi naskah", "RP0": "RP0 ulang penuh", "RP1": "RP1 ulang penuh + PSO", "RP3": "RP3 Field D* + DWA"}
METRIK = {**REP, "laju_mundur": ("Laju mundur (%)", -1)}


def gabung(lama, baru):
    """Ganti semua run kelompok yang diulang (L3-L5) dengan ulangannya; ulangan harus lengkap."""
    k, ganti = ["id", "method", "seed"], lama.group.isin(baru.group.unique())
    assert set(map(tuple, lama.loc[ganti, k].to_numpy())) == set(map(tuple, baru[k].to_numpy())), "ulangan belum lengkap"
    return pd.concat([lama[~ganti], baru], ignore_index=True)


def siapkan(d):
    """Kolom turunan. L5 berhasil bila HOLD dipertahankan, berhenti aman, dan tidak ada jalur terkirim."""
    d = d.copy()
    d["var"] = d.group + " " + d.variation
    d["ok_rep"] = d.status_rep == "OK"
    l5 = (d.status_akhir == "HOLD") & d.aman_berhenti.astype(str).eq("True") & d.d_min_poly.isna()
    d["ok_akhir"] = np.where(d.group == "L5", l5, d.status_akhir == "OK")
    d["aktif"] = [k in AKTIF for k in zip(d.group, d.variation)]
    d["mundur"] = (d.ganti_mode > 0).astype(float).where(d.ok_rep & d.dev_lateral.notna())
    d["laju_mundur"] = 100 * d.groupby(["id", "method"]).mundur.transform("mean")
    return d


def uji(d):
    k = d[d.ok_rep & d.dev_lateral.notna()]
    X = pd.concat([success(d[d.group != "L5"], c, "RP2", LAWAN, True).assign(ukuran=u) for c, u in (("ok_rep", "tanpa HOLD"), ("ok_akhir", "akhir"))])
    return compare(k, METRIK, "RP2", LAWAN), X


def keamanan(d):
    rows = []
    for m in METODE:
        q = d[(d.method == m) & d.d_min_poly.notna()]
        rows.append({"strategi": m, "run mengirim jalur": len(q), "pelanggaran kinematika": int(q.n_viol_kin.sum()),
                     "d_min": float(q.d_min_poly.replace(np.inf, np.nan).min()), "d_min audit": float(q.audit_d_min.min()),
                     "tidak lolos validator": int((q.valid.astype(str) != "True").sum()), "terkirim di L5": int((q.group == "L5").sum())})
    return pd.DataFrame(rows)


def klaim(d, d_margin, t_bud, hasil=None):
    C, X = hasil or uji(d)
    K = keamanan(d)
    t = d[(d.method == "RP2") & d.aktif].t_rep.dropna()
    p95 = float(np.percentile(t, 95))
    dmin = float(K[["d_min", "d_min audit"]].min().min())
    n = int(K["run mengirim jalur"].sum())
    kin, bad, l5 = (int(K[c].sum()) for c in ("pelanggaran kinematika", "tidak lolos validator", "terkirim di L5"))
    out = [dict(klaim="A1", isi="Nol pelanggaran kinematika", hasil=f"{kin} pada {n} run yang mengirim jalur", terbukti=kin == 0),
           dict(klaim="A2", isi="d_min ≥ 0,3 m", hasil=f"minimum {num(dmin, 4)} m (validator dan audit)", terbukti=dmin >= d_margin - 1e-6),
           dict(klaim="A3", isi="Hanya mengirim jalur yang lolos validator", hasil=f"{bad} jalur tidak lolos; {l5} jalur terkirim di L5", terbukti=bad == l5 == 0),
           dict(klaim="K4", isi="p95 t_rep RP2 ≤ 1,0 s", hasil=f"p95 {num(p95)} s, maks {num(float(t.max()))} s, {num(100 * float((t > t_bud).mean()), 1)}% run > 1,0 s",
                terbukti=p95 <= t_bud)]
    c = C[C.kelompok == "Semua"].set_index(["metrik", "lawan"])
    x = X[(X.kelompok == "Semua") & (X.ukuran == "akhir")].set_index("lawan")
    for kode, isi, lab, lawan in (("H1", "RP2 mengganti bagian jalur lebih kecil", REP["pct_ganti"][0], ["RP0", "RP1"]),
                                  ("H2", "Laju mundur lebih kecil daripada versi naskah", METRIK["laju_mundur"][0], ["RP2N"]),
                                  ("H4", "t_rep lebih kecil", REP["t_rep"][0], ["RP1"])):
        q = [c.loc[(lab, b)] for b in lawan]
        out.append(dict(klaim=kode, isi=isi, terbukti=all(r.hasil == "usulan lebih baik" for r in q),
                        hasil="; ".join(f"{num(r.median_usulan)} vs {b} {num(r.median_lawan)} (p {pval(r.p_holm)}, r {num(r.rank_biserial, 2)})" for b, r in zip(lawan, q))))
    q = [(b, x.loc[b]) for b in ("RP0", "RP1", "RP2N")]
    out.insert(6, dict(klaim="H3", isi="SR akhir L1–L4 lebih tinggi", terbukti=all(r.p_holm < 0.05 and r.hanya_usulan > r.hanya_lawan for _, r in q),
                       hasil=f"{q[0][1].berhasil_usulan}/{q[0][1].n} vs " + "; ".join(f"{b} {r.berhasil_lawan}/{r.n} (p {pval(r.p_holm)})" for b, r in q)))
    return out


def tambahan(d, t_bud, out, n=2000):
    """Eksploratif, ditulis setelah hasil terlihat: p95 t_rep RP2 per skenario dengan selang bootstrap atas instans, dan peran tenggat."""
    rng, rows, r = np.random.default_rng(0), [], d[d.aktif]
    for v, q0 in [*r.groupby("var"), ("Semua aktif", r)]:
        for m in ("RP2", "RP1"):
            q = q0[q0.method == m]
            g = [x.t_rep.to_numpy() for _, x in q.groupby("id")]
            b = [np.percentile(np.concatenate([g[j] for j in rng.integers(0, len(g), len(g))]), 95) for _ in range(n)]
            lo, hi = np.percentile(b, [2.5, 97.5])
            rows.append({"Skenario": v, "Strategi": m, "run": len(q), "p95 t_rep (s) [95%]": f"{num(float(np.percentile(q.t_rep, 95)))} [{num(float(lo))}; {num(float(hi))}]",
                         "run > 1,0 s": f"{num(100 * float((q.t_rep > t_bud).mean()), 1)}%", "run ≥ 0,9 s": f"{num(100 * float((q.t_rep >= 0.9).mean()), 1)}%",
                         "PSO dipakai": f"{100 * (q.used_pso.astype(str) == 'True').mean():.0f}%"})
    t = pd.DataFrame(rows)
    t.to_csv(out / "7_tambahan_waktu.csv", index=False)
    return md(t, "Tabel 7. Tambahan (eksploratif): p95 t_rep per skenario", "Tidak direncanakan; dibuat setelah hasil terlihat. Selang = bootstrap atas instans.")


def analisis(f, out, P):
    from scripts.grafik_evaluasi import NAMES, ecdf, pct_bars
    out.mkdir(parents=True, exist_ok=True)
    d, r7 = pd.read_csv(f, low_memory=False), f.with_name("runs_r7.csv")
    if r7.exists():
        d = gabung(d, pd.read_csv(r7, low_memory=False))
    assert not d.duplicated(["id", "method", "seed"]).any() and set(d.method) == set(METODE)
    d = siapkan(d)
    C, X = uji(d)
    K = klaim(d, P.env.d_margin, P.replan.t_bud, (C, X))
    kt = pd.DataFrame([{"Kode": r["klaim"], "Klaim": r["isi"], "Hasil": r["hasil"], "Status": "terbukti" if r["terbukti"] else "TIDAK terbukti"} for r in K])
    kt.to_csv(out / "1_klaim.csv", index=False)
    parts = ["# Evaluasi akhir L1–L5, metode final\n",
             f"{d.id.nunique()} instans baru, {len(d)} eksekusi. Rancangan terkunci: `docs/rencana_evaluasi_akhir.md`.\n",
             md(kt, "Tabel 1. Kriteria dan klaim yang dikunci sebelum data ada")]
    s = keamanan(d)
    s.to_csv(out / "2_keamanan.csv", index=False)
    parts.append(md(s.assign(**{c: s[c].map(lambda v: num(v, 4)) for c in ("d_min", "d_min audit")}), "Tabel 2. Keamanan per strategi"))
    order = [f"{g} {v}" for g, v, _ in VARIASI]
    rows = []
    for v, q in [*((v, d[d["var"] == v]) for v in order), ("Aktif (L1 10/15 m, L2, L3)", d[d.aktif]), ("Semua L1–L4", d[d.group != "L5"])]:
        for m in METODE:
            s = q[q.method == m]
            t = s.t_rep.dropna()
            rows.append({"Skenario": v, "Strategi": m, "run": len(s), "Tanpa HOLD": f"{100 * s.ok_rep.mean():.0f}%", "SR akhir": f"{100 * s.ok_akhir.mean():.0f}%",
                         "t_rep median (s)": num(float(t.median())), "p95 (s)": num(float(np.percentile(t, 95))), "maks (s)": num(float(t.max())),
                         "t_r8 median (s)": num(float(s.t_r8.median()), 2), "Waktu pemulihan median (s)": num(float(s.t_pulih.median()), 1)})
    t = pd.DataFrame(rows)
    t.to_csv(out / "3_per_skenario.csv", index=False)
    parts.append(md(t, "Tabel 3. SR dan waktu per skenario", "SR akhir termasuk rute baru R8. L5: HOLD dipertahankan dan tidak ada jalur dikirim. Waktu pemulihan hanya untuk run yang pulih."))
    k = d[d.ok_rep & d.dev_lateral.notna()]
    rows = []
    for v, q in [*((v, k[k["var"] == v]) for v in order), ("Semua", k)]:
        for m in METODE:
            s = q[q.method == m]
            if len(s):
                M = s.groupby("id")[["dev_lateral", "pct_ganti", "tambah_panjang", "henti", "J_smooth"]].median().median()
                rows.append({"Skenario": v, "Strategi": m, "instans": s.id.nunique(), "Run dengan mundur": f"{100 * s.mundur.mean():.0f}%", "% jalur diganti": num(M.pct_ganti, 1),
                             "Tambahan panjang (m)": num(M.tambah_panjang, 2), "Deviasi lateral maks (m)": num(M.dev_lateral, 2), "J_smooth (1/m³)": num(M.J_smooth, 2),
                             "Tanda henti": num(M.henti, 1), "Galat sambungan maks (m)": num(float(s.galat_pos.max()))})
    t = pd.DataFrame(rows)
    t.to_csv(out / "4_kualitas.csv", index=False)
    parts.append(md(t, "Tabel 4. Mutu jalur hasil perbaikan (tanpa HOLD)", "Median 30 seed per instans, lalu median antar instans."))
    C.to_csv(out / "5_uji.csv", index=False)
    parts.append(md(fmt(C[C.kelompok == "Semua"]), "Tabel 5. Wilcoxon berpasangan RP2 final vs keempat lawan (p Holm per metrik)", "Per kelompok ada di `5_uji.csv`."))
    X.to_csv(out / "6_mcnemar.csv", index=False)
    q = X[X.kelompok.isin(["L3", "L4", "Semua"])]
    F = fmt_mc(q)
    F.insert(0, "SR", list(q.ukuran))
    parts.append(md(F, "Tabel 6. McNemar SR per instans (≥ 15/30 seed), L1–L4"))
    parts.append(tambahan(d, P.replan.t_bud, out))
    (out / "tabel.md").write_text("\n".join(parts), encoding="utf-8")
    g = out.parent / "grafik"
    g.mkdir(exist_ok=True)
    NAMES.update(NAMA)
    q, ms = d[d.group != "L5"], ["RP0", "RP1", "RP3", "RP2N", "RP2"]
    pct_bars(q.groupby(["var", "method"]).ok_akhir.mean().to_dict(), [v for v in order if v[:2] != "L5"], ms, "RP2", "SR akhir perencanaan ulang, 147 instans baru", "Run (%)", g / "1_sr_akhir.png")
    pct_bars(k.groupby(["var", "method"]).mundur.mean().to_dict(), [f"{a} {b}" for a, b in AKTIF], ms, "RP2", "Perbaikan yang memuat manuver mundur, lebih kecil lebih baik", "Run (%)", g / "2_mundur.png")
    ecdf(d[d.aktif], P.replan.t_bud, g / "3_t_rep.png", "L1 10/15 m, L2, L3")
    return parts


def cek_global():
    """J, panjang, dan status P seed 0 dengan config final harus sama dengan hasil evaluasi global."""
    import tempfile
    scs = [s for s in S.load(split="evaluasi") if s["group"] in ("G1", "G3", "G5")]
    lama = pd.read_csv("hasil_evaluasi/global/runs.csv", low_memory=False)
    with tempfile.TemporaryDirectory() as t:
        R.execute(scs, ["P"], [0], Path(t) / "g.csv", cfg=CFG, jobs=4, cache=Path(t) / "c", audit_seed=None, log=lambda *_: None)
        q = pd.read_csv(Path(t) / "g.csv").merge(lama, on=["id", "method", "seed"], suffixes=("", "_lama"))
    sama = (q.status == q.status_lama) & ((q.J == q.J_lama) | (q.J.isna() & q.J_lama.isna()))
    print(f"identik dengan evaluasi global: {int(sama.sum())} dari {len(scs)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fase", required=True, choices=["global", "buat", "jalan", "r7", "analisis"])
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", default="hasil_evaluasi/akhir")
    a = ap.parse_args()
    f = Path(a.out) / "runs.csv"
    if a.fase == "global":
        cek_global()
    elif a.fase == "buat":
        S.save(S.generate(SEED_AKHIR, VARIASI, prefix="akhir-", split="akhir"), FOLDER)
    elif a.fase in ("jalan", "r7"):
        scs = S.load(FOLDER)
        if a.fase == "r7":
            scs, f = [s for s in scs if s["group"] in ("L3", "L4", "L5")], f.with_name("runs_r7.csv")
        R.execute(scs, METODE, range(30), f, cfg=CFG, jobs=a.jobs, cache=Path("out/eval_cache/akhir"), variants=VARIAN, log=lambda *m: print(*m, flush=True))
    else:
        print("\n".join(analisis(f, f.parent / "tabel", R.params(CFG))))


if __name__ == "__main__":
    main()
