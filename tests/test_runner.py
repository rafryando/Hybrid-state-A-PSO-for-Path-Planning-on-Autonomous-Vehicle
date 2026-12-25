"""Fase 8: satu instans kecil per jenis, semua metode; hasil bisa dilanjutkan tanpa duplikasi."""
import csv

import pytest

from hapso.experiments import runner as R
from hapso.experiments import scenarios as S


@pytest.fixture(scope="module")
def P():
    return R.params("tuned")


def pick(group, split="tuning"):
    return S.load(groups=[group], split=split)[0]


@pytest.mark.parametrize("group", ["G1", "G3"])
def test_global_semua_metode(P, group):
    sc = pick(group)
    if group == "G3":
        sc = next(s for s in S.load(groups=["G3"]) if s["variation"] == "2.5x")
    prep = R.prepare_global(sc, P)
    base = R.baseline_config("tuned")
    for m in R.GLOBAL_METHODS:
        r = R.run_global(sc, prep, m, 0, P, base, audit=True)
        assert set(r) <= set(R.G_COLS)
        if r["status"] == "OK":                                  # kriteria 1 dan 2 naskah
            assert r["n_viol_kin"] == 0 and r["audit_d_min"] >= P.env.d_margin - 1e-6
        if m == "B0":
            assert r["J"] == pytest.approx(r["J_P0"], abs=1e-4)


def test_lokal_l1_dan_l5(P):
    sc = next(s for s in S.load(groups=["L1"]) if s["variation"] == "15 m")
    prep = R.prepare_local(sc, P)
    assert prep["hit"][1] - prep["hit"][0] == pytest.approx(15.0)
    r = R.run_local(sc, prep, "RP2", 0, P, audit=True)
    assert set(r) <= set(R.L_COLS) and (r["status_rep"] != "OK" or r["valid"])
    sc = pick("L5")
    r = R.run_local(sc, R.prepare_local(sc, P), "RP0", 0, P)
    assert r["status_akhir"] == "HOLD" and r["aman_berhenti"] and "d_min_poly" not in r   # tidak ada jalur dikirim


def test_lanjut_tanpa_duplikasi(tmp_path):
    scs = [pick("G1")]
    for seeds in ([0], [0, 1]):
        R.execute(scs, ["B0", "B2"], seeds, tmp_path / "g.csv", cfg="tuned", jobs=1, cache=tmp_path / "c", log=lambda *_: None)
    rows = list(csv.DictReader(open(tmp_path / "g.csv")))
    assert sorted((r["method"], r["seed"]) for r in rows) == [("B0", "0"), ("B2", "0"), ("B2", "1")]
