"""Uji pemulihan R8 setelah RP2 berhenti: Hybrid A*-PSO (P, bawaan) vs Field D* + DWA (B5) dan rantai keduanya.

    python -m scripts.uji_r8 --fase tuning     # 36 instans L set tuning, untuk memilih rancangan
    python -m scripts.uji_r8 --fase buat       # bangkitkan 82 instans baru (data/scenarios_r8)
    python -m scripts.uji_r8 --fase jalan      # uji konfirmasi, bisa dilanjutkan
    python -m scripts.uji_r8 --fase analisis   # tabel, uji, keputusan
Rancangan terkunci: docs/rencana_uji_r8.md.
Setiap instans: RP2 dijalankan sekali sampai kendaraan berhenti, lalu semua varian R8 dimulai dari keadaan henti yang SAMA
(pose, peta, jalur), jadi selisihnya hanya berasal dari R8. Konfigurasi configs/planner_pembanding.yaml (B5 sudah terkunci).
"""
import argparse
import copy
import dataclasses
import math
import multiprocessing as mp
import time
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import binomtest

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S
from hapso.experiments import stats as T
from hapso.experiments.metrics import audit_clearance, path_metrics, violations
from hapso.optim.objective import normalizer_from_p0
from hapso.path.builder import from_segments
from scripts.analisis_evaluasi import md, num, pval

CFG = "pembanding"
SEED_R8 = 20261227
FOLDER = S.ROOT / "data" / "scenarios_r8"
VARIASI = [("L4", "alternatif", 40), ("L1", "5 m", 21), ("L5", "tertutup", 21)]
N_MAX_RANTAI = 10_000
VARIAN = {"P": ("P", None), "B5": ("B5", None), "P>B5": ("P>B5", N_MAX_RANTAI)}
SEEDS = 30
REJOIN = {"10 m": {}, "RP2-B": {"s_rejoin_ref": "akhir", "s_rejoin_min": 6.0, "rejoin_ke_tujuan": True}}


def keadaan_henti(sc, P, b5):
    """(LocalReplanner, pose henti) dari HOLD pertama RP2 seed 0, atau None bila RP2 tidak pernah berhenti."""
    got = []
    row = R.run_local(sc, R.prepare_local(sc, P), "RP2", 0, P, b5=b5, at_stop=lambda lr, q: got.append((lr, q)))
    return (got[0] if got else None), row


def pulihkan(lr, pose, r8, n_max, seed, memo=None):
    """Satu pemulihan R8 pada salinan keadaan henti. memo: pencarian Hybrid A* dipakai ulang antar seed, waktunya tetap dihitung."""
    q = copy.copy(lr)
    q.P = dataclasses.replace(lr.P, replan=dataclasses.replace(lr.P.replan, r8_n_max=n_max))
    q.log, q.seed, lama = [], seed, 0.0
    info = {}

    def get(fn):
        nonlocal lama
        if memo is not None and "s" in memo:
            lama = memo["s"].time
        else:
            info["s"] = fn()
            if memo is not None:
                memo["s"] = info["s"]
        info.setdefault("s", (memo or {}).get("s"))
        return info["s"]
    t0 = time.perf_counter()
    out = q.recover(pose, method=r8, get_search=get)
    return out, time.perf_counter() - t0 + lama, info.get("s")


def baris(sc, rejoin, varian, seed, lr, out, t, s, norm, audit):
    P, gm = lr.P, lr.gm
    r = {"id": sc["id"], "group": sc["group"], "variation": sc["variation"], "rejoin": rejoin, "varian": varian, "seed": seed,
         "status": out.status, "action": out.action, "dipakai": out.r8, "t_r8": round(t, 4),
         "ekspansi": s.expansions if s is not None else math.nan, "t_cari": round(s.time, 4) if s is not None else math.nan}
    if out.path is not None:
        n, d, _ = violations(out.path, P, gm)
        r.update({k: round(v, 5) if isinstance(v, float) else v for k, v in path_metrics(out.path, P, gm, norm).items()})
        r.update(n_viol_kin=n, d_min_poly=round(d, 5), valid=n == 0 and d >= P.env.d_margin)
        if audit:
            r["audit_d_min"] = round(audit_clearance(out.path, P, gm), 5)
    return r


def _tuning(sc):
    P, b5 = R.params(CFG), R.baseline_config(CFG)["b5"]
    henti, row = keadaan_henti(sc, P, b5)
    if henti is None:
        return [{"id": sc["id"], "group": sc["group"], "variation": sc["variation"], "varian": "-", "status": "tanpa_henti"}]
    lr, pose = henti
    rows, norm = [], None
    for v in ("P", "B5"):
        out, t, s = pulihkan(lr, pose, v, None, 0)
        if v == "P" and out.path is not None:
            norm = normalizer_from_p0(from_segments(s.segments, P, lr.gm.version), P, lr.gm)
        rows.append(baris(sc, "10 m", v, 0, lr, out, t, s, norm, False))
    return rows


def _uji(sc):
    """Semua varian pada satu instans baru. Baris seed > 0 hanya untuk mutu jalur P (dan P>B5 bila memakai jalur P)."""
    b5, rows = R.baseline_config(CFG)["b5"], []
    for rejoin, over in REJOIN.items():
        if rejoin != "10 m" and sc["group"] != "L4":
            continue
        P = R.params(CFG, {"replan": over})
        henti, row = keadaan_henti(sc, P, b5)
        if henti is None:
            rows.append({"id": sc["id"], "group": sc["group"], "variation": sc["variation"], "rejoin": rejoin, "varian": "-", "seed": 0,
                         "status": "tanpa_henti", "action": row.get("action", row["status_rep"])})
            continue
        lr, pose = henti
        norm, memo = None, {}
        for v in VARIAN if rejoin == "10 m" else ("B5", "P>B5"):
            r8, cap = VARIAN[v]
            out, t, s = pulihkan(lr, pose, r8, cap, 0, memo if v == "P" else None)
            if v == "P" and out.path is not None:
                norm = normalizer_from_p0(from_segments(s.segments, P, lr.gm.version), P, lr.gm)
            rows.append(baris(sc, rejoin, v, 0, lr, out, t, s, norm, True))
            if v == "P":
                ok = out.path is not None
        if rejoin == "10 m" and ok:
            for seed in range(1, SEEDS):
                out, t, s = pulihkan(lr, pose, "P", None, seed, memo)
                rows.append(baris(sc, rejoin, "P", seed, lr, out, t, s, norm, False))
    return rows


KOLOM = ["id", "group", "variation", "rejoin", "varian", "seed", "status", "action", "dipakai", "t_r8", "ekspansi", "t_cari", "panjang", "d_min", "d_rata",
         "J_smooth", "J_steer", "kappa_maks", "ganti_mode", "henti", "J", "J_clear", "n_viol_kin", "d_min_poly", "valid", "audit_d_min"]


def jalankan(scs, f, jobs):
    f.parent.mkdir(parents=True, exist_ok=True)
    done = set(pd.read_csv(f).id) if f.exists() else set()
    todo = [s for s in scs if s["id"] not in done]
    t0 = time.perf_counter()
    with mp.Pool(jobs) as pool:
        for k, rows in enumerate(pool.imap_unordered(_uji, todo, chunksize=1), 1):
            pd.DataFrame(rows, columns=KOLOM).to_csv(f, mode="a", header=not f.exists(), index=False)
            print(f"{k}/{len(todo)} instans, {time.perf_counter() - t0:.0f} s", flush=True)


# ------------------------------------------------------------------ analisis
def per_instans(d):
    """Satu baris per instans x varian (s_rejoin 10 m): SR dan waktu dari seed 0, mutu = median seed. P>B5 mewarisi median P bila jalurnya jalur P."""
    d = d[(d.rejoin == "10 m") & (d.varian != "-")]
    M = ["J", "panjang", "d_rata", "J_smooth", "ganti_mode", "henti"]
    a = d[d.seed == 0].set_index(["id", "varian"])[["group", "status", "dipakai", "t_r8", "ekspansi"]]
    a["ok"] = a.status == "OK"
    q = d.groupby(["id", "varian"])[M].median()
    for i, v in a.index[(a.index.get_level_values(1) == "P>B5") & (a.dipakai == "P")]:
        q.loc[(i, v)] = q.loc[(i, "P")]
    return a.join(q).reset_index()


def uji_utama(x):
    w = {c: x.pivot(index="id", columns="varian", values=c) for c in ("ok", "t_r8", "J")}
    g = x.drop_duplicates("id").set_index("id").group
    l4, l1 = g.index[g == "L4"], g.index[g == "L1"]
    rows = []
    for u, v, lawan, c, ids in (("U1", "P>B5", "P", "ok", l4), ("U2", "B5", "P", "ok", l4), ("U3", "P>B5", "P", "t_r8", l4), ("U4", "P>B5", "B5", "J", l1)):
        q = w[c].loc[ids, [v, lawan]].dropna()
        a, b = q[v], q[lawan]
        if c == "ok":
            p, n10, n01 = T.mcnemar(a.astype(bool), b.astype(bool))
            r = dict(nilai=100 * a.mean(), nilai_lawan=100 * b.mean(), menang=n10, kalah=n01, p=p, arah=n10 > n01)
        else:
            a, b = a.astype(float), b.astype(float)
            r = dict(nilai=a.median(), nilai_lawan=b.median(), menang=int((a < b).sum()), kalah=int((a > b).sum()), p=T.wilcoxon(a, b),
                     arah=int((a < b).sum()) > int((a > b).sum()))
        rows.append({"uji": u, "varian": v, "lawan": lawan, "ukuran": c, "n": len(q), **r})
    t = pd.DataFrame(rows)
    t["p_holm"] = T.holm(t.p)
    t["lolos"] = (t.p_holm < 0.05) & t.arah
    return t


def keamanan(d, x, v, d_margin):
    q = d[(d.varian == v) & d.panjang.notna()]
    ok = x[x.group != "L5"].pivot(index="id", columns="varian", values="ok").astype(bool)
    r = {"varian": v, "jalur terkirim": len(q), "pelanggaran": int(q.n_viol_kin.sum()), "tidak valid": int((q.valid.astype(str) != "True").sum()),
         "d_min": float(q.d_min_poly.replace(np.inf, np.nan).min()), "d_min audit": float(q.audit_d_min.min()),
         "terkirim di L5": int((q.group == "L5").sum()), "gagal padahal P berhasil": int((ok["P"] & ~ok[v]).sum())}
    r["lolos"] = (r["pelanggaran"] == r["tidak valid"] == r["terkirim di L5"] == r["gagal padahal P berhasil"] == 0
                  and min(r["d_min"], r["d_min audit"]) >= d_margin - 1e-6)
    return r


def putuskan(U, K):
    u, k = dict(zip(U.uji, U.lolos)), {r["varian"]: r["lolos"] for r in K}
    if u["U1"] and u["U3"] and u["U4"] and k["P>B5"]:
        return "P>B5"
    return "B5" if u["U2"] and k["B5"] else "P"


def analisis(f, out, d_margin):
    out.mkdir(parents=True, exist_ok=True)
    d = pd.read_csv(f)
    assert not d.duplicated(["id", "rejoin", "varian", "seed"]).any()
    x = per_instans(d)
    U, K = uji_utama(x), [keamanan(d, x, v, d_margin) for v in VARIAN]
    z = d[(d.seed == 0) & (d.rejoin == "10 m")].pivot(index="id", columns="varian", values=["dipakai", "panjang", "J_smooth"])
    sama = z[z["dipakai", "P>B5"] == "P"]
    identik = int(((sama["panjang", "P"] == sama["panjang", "P>B5"]) & (sama["J_smooth", "P"] == sama["J_smooth", "P>B5"])).sum())
    n_tanpa = int(d[(d.rejoin == "10 m") & (d.varian == "-")].id.nunique())
    x.to_csv(out / "per_instans.csv", index=False)
    U.to_csv(out / "1_uji_utama.csv", index=False)
    pd.DataFrame(K).to_csv(out / "2_keamanan.csv", index=False)
    sat = lambda r, v: f"{num(v, 0)}%" if r.ukuran == "ok" else num(float(v), 3)
    nama = {"ok": "SR R8 di L4", "t_r8": "t_r8 di L4 (s, median)", "J": "J di L1 5 m (median)"}
    parts = [f"Keputusan menurut aturan terkunci: **{putuskan(U, K)}**.\n",
             f"Instans tanpa henti (tidak dipakai): {n_tanpa}. Jalur P>B5 yang berasal dari P identik dengan P pada seed 0: {identik} dari {len(sama)}.\n",
             md(pd.DataFrame([{"Uji": r.uji, "Ukuran": nama[r.ukuran], "Varian": r.varian, "Lawan": r.lawan, "n": r.n, "Nilai varian": sat(r, r.nilai),
                               "Nilai lawan": sat(r, r.nilai_lawan), "Varian lebih baik": r.menang, "Lawan lebih baik": r.kalah, "p Holm": pval(r.p_holm),
                               "Mendukung varian": "ya" if r.lolos else "tidak"} for r in U.itertuples()]), "Tabel 1. Uji utama"),
             md(pd.DataFrame([{**r, "d_min": num(r["d_min"], 4), "d_min audit": num(r["d_min audit"], 4), "lolos": "ya" if r["lolos"] else "TIDAK"} for r in K]),
                "Tabel 2. Syarat keamanan")]
    rows = []
    for rejoin, q0 in d[(d.varian != "-") & (d.seed == 0)].groupby("rejoin"):
        for (g, v), q in q0.groupby(["group", "varian"]):
            k, n = int((q.status == "OK").sum()), len(q)
            ci = binomtest(k, n).proportion_ci()
            rows.append({"s_rejoin": rejoin, "Skenario": g, "R8": v, "n": n, "Rute baru": k, "SR [95% CP]": f"{100 * k / n:.0f}% [{100 * ci.low:.0f}; {100 * ci.high:.0f}]",
                         "dari B5": int((q.dipakai == "B5").sum()), "t_r8 median (s)": num(float(q.t_r8.median()), 2),
                         "p95 (s)": num(float(q.t_r8.quantile(0.95)), 2), "maks (s)": num(float(q.t_r8.max()), 2)})
    t = pd.DataFrame(rows)
    t.to_csv(out / "3_sr_waktu.csv", index=False)
    parts.append(md(t, "Tabel 3. SR dan waktu R8", "Di L5 hasil yang benar adalah 0 rute baru (HOLD dipertahankan)."))
    rows = []
    for g in ("L1", "L4"):
        q = x[(x.group == g) & x.ok]
        both = set.intersection(*(set(q[q.varian == v].id) for v in VARIAN))
        for lab, ids in (("semua yang berhasil", None), ("berhasil di ketiganya", both)):
            for v in VARIAN:
                k = q[(q.varian == v) & (q.id.isin(both) if ids is not None else True)]
                rows.append({"Skenario": g, "Instans": lab, "R8": v, "n": len(k), **{n: num(float(k[c].median()), dg) for c, n, dg in (
                    ("J", "J", 3), ("panjang", "Panjang (m)", 1), ("d_rata", "Clearance rata-rata (m)", 2), ("J_smooth", "J_smooth (1/m³)", 2),
                    ("ganti_mode", "Ganti mode", 1), ("henti", "Tanda henti", 1))}})
    t = pd.DataFrame(rows)
    t.to_csv(out / "4_mutu.csv", index=False)
    parts.append(md(t, "Tabel 4. Mutu rute baru (median antar instans dari median seed)", "J hanya terdefinisi bila P₀ Hybrid A* ada, karena dinormalkan terhadapnya."))
    (out / "tabel.md").write_text("\n".join(parts), encoding="utf-8")
    return parts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fase", required=True, choices=["tuning", "buat", "jalan", "analisis"])
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", default="hasil_evaluasi/uji_r8")
    a = ap.parse_args()
    out = Path(a.out)
    if a.fase == "buat":
        return S.save(S.generate(SEED_R8, VARIASI, prefix="r8-", split="uji_r8"), FOLDER)
    if a.fase == "jalan":
        return jalankan(sorted(S.load(FOLDER), key=lambda s: "L4 L1 L5".index(s["group"])), out / "runs.csv", a.jobs)
    if a.fase == "analisis":
        return print("\n".join(analisis(out / "runs.csv", out / "tabel", R.params(CFG).env.d_margin)))
    out.mkdir(parents=True, exist_ok=True)
    kasus = [("L1", "5 m"), ("L3", "dua"), ("L4", "alternatif"), ("L5", "tertutup")]
    scs = [s for s in S.load(split="tuning") if (s["group"], s["variation"]) in kasus]
    with mp.Pool(a.jobs) as pool:
        rows = [r for x in pool.imap_unordered(_tuning, scs[::-1], chunksize=1) for r in x]
    pd.DataFrame(rows).sort_values(["id", "varian"]).to_csv(out / "tuning.csv", index=False)


if __name__ == "__main__":
    main()
