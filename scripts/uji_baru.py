"""Uji konfirmasi rumus s_rejoin pada 126 instans L baru. Rancangan terkunci: docs/rencana_uji_baru.md.

    python -m scripts.uji_baru --buat            # bangkitkan instans (data/scenarios_baru)
    python -m scripts.uji_baru --jalan --jobs 3  # 15.246 eksekusi, bisa dilanjutkan
    python -m scripts.uji_baru                   # tabel, uji, keputusan
"""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.experiments import stats as T
from scripts.analisis_evaluasi import REP, compare, fmt, fmt_mc, md, num, pval, success
from scripts.grafik_evaluasi import NAMES, pct_bars

SEED_BARU = 20261226
FOLDER = S.ROOT / "data" / "scenarios_baru"
VARIASI = [("L1", "10 m", 21), ("L1", "15 m", 21), ("L2", "koridor", 21), ("L3", "dua", 21), ("L4", "alternatif", 21), ("L5", "tertutup", 21)]
VARIAN = {"RP2-10": ("RP2", {"replan": {"s_rejoin_ref": "awal", "s_rejoin_min": 10.0}}),
          "RP2-A": ("RP2", {"replan": {"s_rejoin_ref": "akhir", "s_rejoin_min": 5.14}}),
          "RP2-B": ("RP2", {"replan": {"s_rejoin_ref": "akhir", "s_rejoin_min": 6.0, "rejoin_ke_tujuan": True}})}
METODE = ["RP0", "RP1", *VARIAN]
MARGIN = 5.0                                    # poin persen, syarat keamanan 1
NAMES.update({"RP2-10": "RP2 10 m (aktif)", "RP2-A": "RP2-A akhir 5,14 m", "RP2-B": "RP2-B akhir 6 m"})


def boot(d, n=10000, seed=0):
    """Selang bootstrap 95% rerata selisih per instans."""
    d = np.asarray(d, float)
    m = d[np.random.default_rng(seed).integers(0, len(d), (n, len(d)))].mean(axis=1)
    return float(d.mean()), *(float(v) for v in np.percentile(m, [2.5, 97.5]))


def persen(d, col):
    """Persen seed per instans x strategi."""
    return (100 * d.groupby(["id", "method"])[col].mean()).unstack()


def utama(d):
    """U1-U3 pada laju mundur per instans."""
    W = persen(d[d.ok_rep], "mundur")
    rows = []
    for u, a, b in (("U1", "RP2-A", "RP2-10"), ("U2", "RP2-B", "RP2-10"), ("U3", "RP2-B", "RP2-A")):
        q = W[[a, b]].dropna()
        e, lo, hi = boot(q[a] - q[b])
        rows.append({"uji": u, "varian": a, "lawan": b, "n": len(q), "mundur_varian": q[a].mean(), "mundur_lawan": q[b].mean(), "selisih": e,
                     "lo": lo, "hi": hi, "lebih_jarang": int((q[a] < q[b]).sum()), "lebih_sering": int((q[a] > q[b]).sum()),
                     "p": T.wilcoxon(q[a], q[b])})
    t = pd.DataFrame(rows)
    t["p_holm"] = T.holm(t.p)
    return t


def aman(d):
    """Syarat 1: selisih laju tanpa HOLD (L1-L3)."""
    W = persen(d[d.group.isin(["L1", "L2", "L3"])], "ok_rep")
    rows = []
    for a, b in (("RP2-A", "RP2-10"), ("RP2-B", "RP2-10"), ("RP2-B", "RP2-A")):
        e, lo, hi = boot(W[a] - W[b])
        rows.append({"varian": a, "lawan": b, "n": len(W), "tanpa_hold_varian": W[a].mean(), "tanpa_hold_lawan": W[b].mean(), "selisih": e, "lo": lo,
                     "hi": hi, "aman": lo > -MARGIN})
    return pd.DataFrame(rows)


def mutu(d, m, d_margin):
    """Syarat 2 untuk satu strategi."""
    q = d[(d.method == m) & d.d_min_poly.notna()]
    r = {"strategi": m, "jalur terkirim": len(q), "pelanggaran": int(q.n_viol_kin.sum()),
         "tidak valid": int((~q.valid.astype(str).eq("True")).sum()), "d_min": float(q.d_min_poly.replace(np.inf, np.nan).min()),
         "d_min audit": float(q.audit_d_min.min()), "terkirim di L5": int((q.group == "L5").sum())}
    r["lolos"] = r["pelanggaran"] == r["tidak valid"] == r["terkirim di L5"] == 0 and min(r["d_min"], r["d_min audit"]) >= d_margin - 1e-6
    return r


def putuskan(U, A, Q):
    u, q = U.set_index("uji"), {r["strategi"]: r["lolos"] for r in Q}
    baik = lambda k: bool(u.p_holm[k] < 0.05 and u.selisih[k] < 0)
    ok = {(r.varian, r.lawan): bool(r.aman) for r in A.itertuples()}
    if baik("U2") and baik("U3") and ok["RP2-B", "RP2-10"] and ok["RP2-B", "RP2-A"] and q["RP2-B"]:
        return "RP2-B"
    if baik("U1") and ok["RP2-A", "RP2-10"] and q["RP2-A"]:
        return "RP2-A"
    return "RP2-10"


def analisis(f, out, P):
    out.mkdir(parents=True, exist_ok=True)
    d = pd.read_csv(f, low_memory=False)
    assert not d.duplicated(["id", "method", "seed"]).any() and set(d.method) == set(METODE)
    d["ok_rep"] = d.status_rep == "OK"
    d["mundur"] = d.ganti_mode > 0
    d["var"] = d.group + " " + d.variation
    l5 = (d.status_akhir == "HOLD") & d.aman_berhenti.astype(str).eq("True") & d.d_min_poly.isna()
    d["ok_akhir"] = np.where(d.group == "L5", l5, d.status_akhir == "OK")
    U, A, Q = utama(d), aman(d), [mutu(d, m, P.env.d_margin) for m in METODE]
    pilih = putuskan(U, A, Q)
    for n, t in (("1_uji_utama", U), ("2_keamanan", A), ("3_mutu", pd.DataFrame(Q))):
        t.to_csv(out / f"{n}.csv", index=False)
    sl = lambda r: f"{num(r.selisih, 1)} [{num(r.lo, 1)}; {num(r.hi, 1)}]"
    parts = [f"Keputusan menurut aturan terkunci: **{pilih}** ({NAMES[pilih]}).\n",
             md(pd.DataFrame([{"Uji": r.uji, "Varian": r.varian, "Lawan": r.lawan, "n": r.n, "Mundur varian (%)": num(r.mundur_varian, 1),
                               "Mundur lawan (%)": num(r.mundur_lawan, 1), "Selisih [95%]": sl(r), "Lebih jarang": r.lebih_jarang,
                               "Lebih sering": r.lebih_sering, "p Holm": pval(r.p_holm)} for r in U.itertuples()]),
                "Tabel 1. Uji utama: laju mundur per instans", "Instans tanpa HOLD di kedua strategi."),
             md(pd.DataFrame([{"Varian": r.varian, "Lawan": r.lawan, "n": r.n, "Tanpa HOLD varian (%)": num(r.tanpa_hold_varian, 1),
                               "Tanpa HOLD lawan (%)": num(r.tanpa_hold_lawan, 1), "Selisih [95%]": sl(r), "Aman": "ya" if r.aman else "TIDAK"}
                              for r in A.itertuples()]), "Tabel 2. Syarat keamanan 1: laju tanpa HOLD, L1–L3", f"Aman bila batas bawah > −{MARGIN:.0f} poin."),
             md(pd.DataFrame([{**r, "d_min": num(r["d_min"], 4), "d_min audit": num(r["d_min audit"], 4), "lolos": "ya" if r["lolos"] else "TIDAK"}
                              for r in Q]), "Tabel 3. Syarat keamanan 2: mutu jalur terkirim")]
    rows = []
    act = d[d.group.isin(["L1", "L2", "L3"])]
    for v, q in [*d.groupby("var"), ("Semua L1–L3", act), ("Semua L1–L4", d[d.group != "L5"])]:
        for m in METODE:
            s = q[q.method == m]
            k = s[s.ok_rep]
            rows.append({"Skenario": v, "Strategi": m, "run": len(s), "Tanpa HOLD": f"{100 * s.ok_rep.mean():.0f}%", "SR akhir": f"{100 * s.ok_akhir.mean():.0f}%",
                         "Mundur": f"{100 * k.mundur.mean():.0f}%" if len(k) else "–",
                         "Tambahan panjang (m)": num(float(k.groupby("id").tambah_panjang.median().median()), 2) if len(k) else "–",
                         "t_rep median (s)": num(float(s.t_rep.median())), "t_rep p95 (s)": num(float(s.t_rep.quantile(0.95))),
                         "t_rep maks (s)": num(float(s.t_rep.max()))})
    t = pd.DataFrame(rows)
    t.to_csv(out / "4_per_skenario.csv", index=False)
    parts.append(md(t, "Tabel 4. Hasil per skenario", "L5: SR akhir = HOLD dipertahankan dan tidak ada jalur dikirim."))
    k = d[d.ok_rep & d.dev_lateral.notna()].copy()
    k["laju_mundur"] = 100 * k.groupby(["id", "method"]).mundur.transform("mean")
    M = {**REP, "laju_mundur": ("Laju mundur (%)", -1)}
    C = pd.concat([compare(k, M, v, ["RP0", "RP1"]).assign(usulan=v) for v in ("RP2-A", "RP2-B")])
    C.to_csv(out / "5_uji_sekunder.csv", index=False)
    for v in ("RP2-A", "RP2-B"):
        parts.append(md(fmt(C[(C.usulan == v) & (C.kelompok == "Semua")]), f"Tabel 5{v[-1].lower()}. Uji sekunder: {v} (usulan) vs RP0 dan RP1"))
    rows = []
    for v in ("RP2-A", "RP2-B"):
        for b in ("RP0", "RP1"):
            for c, lab in (("laju_mundur", "Laju mundur (poin)"), ("tambah_panjang", "Tambahan panjang (m)"), ("pct_ganti", "% jalur diganti (poin)")):
                W = k.groupby(["id", "method"])[c].median().unstack()[[v, b]].dropna()
                e, lo, hi = boot(W[v] - W[b])
                rows.append({"Varian": v, "Lawan": b, "Ukuran": lab, "n": len(W), "Rerata selisih [95%]": f"{num(e, 2)} [{num(lo, 2)}; {num(hi, 2)}]"})
    t = pd.DataFrame(rows)
    t.to_csv(out / "6_selang.csv", index=False)
    parts.append(md(t, "Tabel 6. Selang bootstrap 95% rerata selisih per instans", "Selisih = varian − lawan; negatif berarti varian lebih kecil."))
    X = pd.concat([success(d[d.group != "L5"], c, v, ["RP2-10", "RP0", "RP1"], True).assign(ukuran=u, usulan=v)
                   for v in ("RP2-A", "RP2-B") for c, u in (("ok_rep", "tanpa HOLD"), ("ok_akhir", "akhir"))])
    X.to_csv(out / "7_mcnemar.csv", index=False)
    X = X[X.kelompok == "Semua"]
    F = fmt_mc(X)
    F.insert(0, "SR", X.ukuran)
    F.insert(0, "Usulan", X.usulan)
    parts.append(md(F, "Tabel 7. McNemar SR per instans (≥ 15/30 seed), L1–L4"))
    (out / "tabel.md").write_text("\n".join(parts), encoding="utf-8")
    q = act[act.ok_rep]
    pct_bars(q.groupby(["var", "method"]).mundur.mean().to_dict(), sorted(q["var"].unique()), METODE, pilih,
             "Perbaikan yang memuat manuver mundur, instans baru", "Run (%)", out / "mundur.png")
    return parts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--buat", action="store_true")
    ap.add_argument("--jalan", action="store_true")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--smoke", action="store_true", help="1 instans per variasi dari set tuning lama, 2 seed, keluaran di out/")
    ap.add_argument("--data", default="hasil_evaluasi/uji_baru/runs.csv")
    a = ap.parse_args()
    if a.buat:
        S.save(S.generate(SEED_BARU, VARIASI, prefix="baru-", split="uji_baru"), FOLDER)
        return
    f, cache = Path(a.data), Path("out/eval_cache/uji_baru")
    if a.jalan:
        scs, seeds = S.load(FOLDER), range(30)
        if a.smoke:
            f, cache, seeds = Path("out/smoke_uji_baru/runs.csv"), Path("out/eval_cache/smoke_uji_baru"), range(2)
            scs = [next(s for s in S.load(split="tuning") if (s["group"], s["variation"]) == v[:2]) for v in VARIASI]
        R.execute(scs, METODE, seeds, f, cfg="evaluasi_sr10", jobs=a.jobs, cache=cache, variants=VARIAN, log=lambda *m: print(*m, flush=True))
        return
    print("\n".join(analisis(f, f.parent / "tabel", R.params("evaluasi_sr10"))))


if __name__ == "__main__":
    main()
