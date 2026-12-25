"""Aturan keputusan dan penyusunan data uji R8 (data buatan)."""
import numpy as np
import pandas as pd

from scripts import uji_r8 as U


def data(ok_p=5, b5_ok=40, j_rantai=0.2, j_b5=0.25):
    """40 L4 dan 21 L1; P berhasil di ok_p instans L4, B5 di b5_ok instans pertama."""
    rows = []
    for k in range(61):
        g = "L4" if k < 40 else "L1"
        p_ok = g == "L1" or k < ok_p
        for v in U.VARIAN:
            pakai = "P" if g == "L1" and v != "B5" else ("P" if v == "P" and p_ok else "B5" if v != "P" and (g == "L1" or k < b5_ok) else "")
            for seed in range(3 if v == "P" and p_ok else 1):
                rows.append(dict(id=f"i{k}", group=g, rejoin="10 m", varian=v, seed=seed, status="OK" if pakai else "HOLD", dipakai=pakai, ekspansi=1,
                                 t_r8={"P": 35.0, "B5": 2.0, "P>B5": 4.0}[v] + k / 100, J=np.nan if g == "L4" else (j_b5 if v == "B5" else j_rantai + 0.1 * seed) + k / 1e4,
                                 panjang=30.0, d_rata=1.0, J_smooth=0.1, ganti_mode=0, henti=0, n_viol_kin=0, d_min_poly=0.4, valid=True, audit_d_min=0.4))
    d = pd.DataFrame(rows).astype({"valid": object})
    d.loc[d.status == "HOLD", ["panjang", "J_smooth", "valid", "d_min_poly"]] = np.nan
    return d


def putusan(d):
    x = U.per_instans(d)
    t = U.uji_utama(x)
    return U.putuskan(t, [U.keamanan(d, x, v, 0.3) for v in U.VARIAN]), t.set_index("uji"), x


def test_rantai_dipilih_bila_semua_uji_mendukung():
    p, t, x = putusan(data(j_b5=0.45))
    assert p == "P>B5" and t.lolos.all() and (t.menang["U1"], t.kalah["U1"]) == (35, 0)
    assert x[(x.id == "i50") & (x.varian == "P>B5")].J.iloc[0] == x[(x.id == "i50") & (x.varian == "P")].J.iloc[0]    # median seed P diwariskan


def test_tanpa_keunggulan_mutu_kembali_ke_b5():
    p, t, _ = putusan(data(j_b5=0.2))
    assert not t.lolos["U4"] and p == "B5"


def test_kehilangan_instans_yang_berhasil_di_p_menggugurkan():
    d = data(j_b5=0.45)
    m = (d.id == "i0") & d.varian.isin(["B5", "P>B5"])
    d.loc[m, "status"], d.loc[m, "dipakai"] = "HOLD", ""
    assert putusan(d)[0] == "P"
    d = data(j_b5=0.45)
    d.loc[(d.varian == "P>B5") & (d.id == "i3"), "d_min_poly"] = 0.29
    assert putusan(d)[0] == "B5"


def test_b5_tidak_lebih_baik_tetap_p():
    assert putusan(data(ok_p=5, b5_ok=6, j_b5=0.45))[0] == "P"
