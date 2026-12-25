"""Fungsi tabel analisis dengan data kecil yang jawabannya bisa dihitung tangan."""
import numpy as np
import pandas as pd
import pytest

from scripts.analisis_evaluasi import compare, success


def data():
    rows = []
    for i in range(10):
        for m, off in (("P", 0.0), ("B0", 1.0), ("B1", 0.0)):
            for s in range(3 if m == "P" else 1):
                rows.append({"group": "G1" if i < 5 else "G2", "id": f"i{i}", "method": m, "seed": s,
                             "J": 1.0 + i + off + ((s - 1) * 0.1 if m == "P" else 0.0), "d": 5.0 + i + off, "ok": not (m == "P" and i < 2 and s > 0)})
    return pd.DataFrame(rows)


def test_compare_median_seed_arah_dan_holm():
    C = compare(data(), {"J": ("J", -1), "d": ("d", 1)}, "P", ["B0", "B1"]).set_index(["kelompok", "metrik", "lawan"])
    r = C.loc[("Semua", "J", "B0")]
    assert r.n == 10 and r.median_usulan == pytest.approx(5.5) and r.median_lawan == pytest.approx(6.5)
    assert r.delta_m_pct == pytest.approx(100 / 6.5) and r.rank_biserial == 1.0 and r.hasil == "usulan lebih baik"
    assert C.loc[("Semua", "d", "B0")].hasil == "usulan lebih buruk"           # metrik yang lebih besar lebih baik
    b1 = C.loc[("Semua", "J", "B1")]
    assert r.p_holm == pytest.approx(2 * r.p) and b1.hasil == "tidak signifikan"
    assert C.loc[("G1", "J", "B0")].n == 5


def test_success_ambang_setengah_seed():
    X = success(data(), "ok", "P", ["B0"], True).set_index("kelompok")
    assert X.loc["Semua", "berhasil_usulan"] == 8 and X.loc["Semua", "hanya_lawan"] == 2     # 1/3 seed = gagal
    assert X.loc["Semua", "p"] == pytest.approx(0.5) and X.loc["G2", "p"] == 1.0
