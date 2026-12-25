"""Fase 8: skenario G1-G5 dan L1-L5 (Tabel 3.8)."""
from collections import Counter

import numpy as np
import pytest

from hapso.experiments import scenarios as S
from hapso.params import load_params


@pytest.fixture(scope="module")
def scs():
    return S.load()


def test_jumlah_dan_pembagian(scs):
    assert len(scs) == 470 and len({s["id"] for s in scs}) == 470
    ev = [s for s in scs if s["split"] == "evaluasi"]
    assert sum(s["group"][0] == "G" for s in ev) == 182 and sum(s["group"][0] == "L" for s in ev) == 147
    for (g, v), n in Counter((s["group"], s["variation"]) for s in scs).items():
        t = sum(s["split"] == "tuning" for s in scs if (s["group"], s["variation"]) == (g, v))
        assert t == round(0.3 * n)


def test_g5_di_luar_pasangan_tuning_lama(scs):
    from scripts.run_global import G5_PAIRS
    old = {frozenset(p) for p in G5_PAIRS}
    new = [frozenset(s["campus"]) for s in scs if s["group"] == "G5"]
    assert len(set(new)) == 20 and not old & set(new)


def test_pose_awal_tujuan_bebas(scs):
    P = load_params()
    for s in scs:
        if "campus" in s:
            continue
        gm, a, b, _ = S.instance(s, P)
        assert S.pose_ok(gm, P, a) and S.pose_ok(gm, P, b), s["id"]
        assert S.connected(gm, P, a, b), s["id"]


def test_kepadatan_g2_dan_celah_g3(scs):
    for s in scs:
        if s["group"] == "G2" and s["id"].endswith("0"):
            gm = S.rasterize(s)
            k = int(S.PAD / 0.2)
            assert gm.grid[k:-k, k:-k].mean() == pytest.approx(float(s["variation"][:-1]) / 100, abs=0.03)
        if s["group"] == "G3":
            lo, hi = s["map"]["obstacles"]
            gap = min(p[1] for p in hi["pts"]) - max(p[1] for p in lo["pts"])
            assert gap == pytest.approx(float(s["variation"][:-1]) * 1.455)


def test_generator_deterministik():
    P = load_params()
    a, b = (S._make_global("G2", "10%", np.random.default_rng([1, 2, 3]), P) for _ in range(2))
    assert a == b


def test_set_baru_terpisah_dari_set_lama(scs):
    """Seed induk lain -> instans lain; id berprefiks supaya cache dan data tidak tercampur."""
    var = [("L1", "10 m", 2), ("L4", "alternatif", 2)]
    a = S.generate(20261226, var, prefix="baru-", split="uji_baru")
    assert len(a) == 4 and {s["split"] for s in a} == {"uji_baru"} and {s["group"] for s in a} == {"L1", "L4"}
    assert not {s["id"] for s in a} & {s["id"] for s in scs}
    geo = lambda s: (str(s["map"]), str(s["events"]))
    assert not {geo(s) for s in a} & {geo(s) for s in scs if s["group"][0] == "L"}
    b = S.generate(S.MASTER_SEED, var)                                    # seed lama: geometri sama dengan berkas lama
    lama = {s["id"]: geo(s) for s in scs if s["group"][0] == "L"}
    assert all(geo(s) == lama[s["id"]] for s in b)
