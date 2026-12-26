"""Penilaian klaim evaluasi akhir (data buatan)."""
import numpy as np
import pandas as pd
import pytest

from scripts import evaluasi_akhir as E


def data(mundur=0.1, akhir_l4=1.0, t=0.9, ganti=50.0):
    rows, rng = [], np.random.default_rng(0)
    for g, v, n in E.VARIASI:
        for k in range(n):
            for m in E.METODE:
                for seed in range(1 if m in ("RP0", "RP3") else 6):
                    aktif = (g, v) in E.AKTIF
                    rp2 = m == "RP2"
                    akhir = "HOLD" if g == "L5" or (g == "L4" and rng.uniform() >= (akhir_l4 if rp2 else 0.1)) else "OK"
                    rows.append(dict(id=f"{g}-{v}-{k}", group=g, variation=v, method=m, seed=seed, status_rep="OK" if aktif else "HOLD", status_akhir=akhir,
                                     t_rep=(t if rp2 else 0.97) + 0.0001 * k if aktif else 0.01, valid=True if akhir == "OK" else np.nan, n_viol_kin=0 if akhir == "OK" else np.nan,
                                     d_min_poly=0.4 if akhir == "OK" else np.nan, audit_d_min=0.4 if akhir == "OK" else np.nan, aman_berhenti=True,
                                     ganti_mode=(seed < 6 * mundur if rp2 else seed < 4) * 1 if aktif else np.nan,
                                     pct_ganti=(ganti if rp2 or m == "RP2N" else 94) + 0.01 * k if aktif else np.nan, t_r8=np.nan if aktif else 3.0, t_pulih=np.nan if aktif else 5.0,
                                     **{c: 1.0 + 0.01 * k if aktif else np.nan for c in ("dev_lateral", "tambah_panjang", "henti", "J_smooth")}))
    return E.siapkan(pd.DataFrame(rows).astype({"valid": object}))


def nilai(d):
    return {r["klaim"]: r["terbukti"] for r in E.klaim(d, 0.3, 1.0)}


def test_semua_klaim_terbukti():
    assert all(nilai(data()).values()) and set(nilai(data())) == {"A1", "A2", "A3", "K4", "H1", "H2", "H3", "H4"}


def test_k4_memakai_run_yang_menghitung_perbaikan():
    """p95 dihitung tanpa HOLD instan (L1 5 m, L4, L5); jika dicampur, nilainya tampak lebih kecil."""
    d = data(t=1.05)
    assert not nilai(d)["K4"] and not nilai(d)["H4"] and nilai(d)["H1"]


def test_klaim_gugur_satu_per_satu():
    assert not nilai(data(mundur=0.7))["H2"]
    assert not nilai(data(akhir_l4=0.1))["H3"]
    assert not nilai(data(ganti=95.0))["H1"]
    d = data()
    d.loc[(d.method == "RP2") & (d.group == "L1") & (d.seed == 0), "valid"] = False
    assert not nilai(d)["A3"] and nilai(d)["A1"]
    d = data()
    d.loc[d.index[(d.method == "RP2") & (d.group == "L5")][0], "d_min_poly"] = 0.5
    assert not nilai(d)["A3"]


def test_gabung_mengganti_seluruh_kelompok_yang_diulang():
    """Run L3-L5 diganti utuh oleh ulangan R7; L1 dan L2 tidak tersentuh. Ulangan yang belum lengkap ditolak."""
    lama = data().drop(columns=["var", "ok_rep", "ok_akhir", "aktif", "mundur", "laju_mundur"]).assign(t_rep=1.0)
    baru = lama[lama.group.isin(["L3", "L4", "L5"])].assign(t_rep=2.0)
    g = E.gabung(lama, baru)
    assert len(g) == len(lama) and not g.duplicated(["id", "method", "seed"]).any()
    assert (g[g.group.isin(["L1", "L2"])].t_rep == 1.0).all() and (g[~g.group.isin(["L1", "L2"])].t_rep == 2.0).all()
    with pytest.raises(AssertionError):
        E.gabung(lama, baru.iloc[1:])
