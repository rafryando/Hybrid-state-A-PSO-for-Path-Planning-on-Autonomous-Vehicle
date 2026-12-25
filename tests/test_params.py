import dataclasses
import math

import pytest

from hapso.params import load_params


@pytest.fixture(scope="module")
def P():
    return load_params()


def test_angka_turunan(P):
    assert P.d_stop == pytest.approx(2.0)
    assert P.d_det == pytest.approx(14.286)
    assert P.t_bud_theoretical == pytest.approx(5.69, abs=0.005)
    assert P.inflation_radius == pytest.approx(1.0275, abs=1e-4)  # ~1.03 m
    assert P.s_rejoin == pytest.approx(5.14)
    assert P.s_p == pytest.approx(0.3)
    assert math.degrees(P.steer_step_max) == pytest.approx(9.0)
    assert P.kappa_max == pytest.approx(1 / 3)
    assert P.vehicle.u_ref * P.kappa_max == pytest.approx(0.5)
    assert P.vehicle.u_ref * P.kappa_max <= P.vehicle.r_max


def test_bodi_dan_siklus(P):
    assert P.body_front_x == pytest.approx(1.21)
    assert P.body_rear_x == pytest.approx(-1.36)
    assert P.body_front_x - P.body_rear_x == pytest.approx(P.vehicle.body_length)
    assert P.vehicle.u_ref / 20 == pytest.approx(0.075)
    assert P.vehicle.u_ref / 20 > P.ds
    assert P.search.h_factor <= 1 / 1.082


def test_margin_hanya_untuk_terukur():
    from hapso.params import _effective
    assert _effective({"value": 2.0, "status": "Rancangan", "kind": "upper"}) == 2.0
    assert _effective({"value": 2.0, "status": "Terukur", "kind": "upper"}) == pytest.approx(1.7)
    assert _effective({"value": 3.0, "status": "Terukur", "kind": "lower"}) == pytest.approx(3 / 0.85)


def test_override_resolusi():
    P = load_params(r_m=0.1)
    assert P.s_p == pytest.approx(0.15)


def test_config_tuned_hanya_beda_di_baris_tuning(monkeypatch):
    from hapso.params import load_params, planner_config_path
    base = load_params(planner_yaml=planner_config_path("rev14"))
    tuned = load_params(planner_yaml=planner_config_path("tuned"))
    monkeypatch.delenv("HAPSO_PLANNER")
    assert load_params().search == tuned.search                               # default aplikasi = tuned
    assert (base.search.h_weight, base.search.h_factor) == (1.0, 0.92)       # naskah rev14
    assert (tuned.search.h_weight, tuned.search.h_factor) == (2.0, 1.0)
    assert (base.search.rs_radius, base.pso.node_spacing_max) == (None, 5.0)
    assert (tuned.search.rs_radius, tuned.pso.node_spacing_max) == (4.0, 3.0)
    assert (tuned.pso.eps_S, tuned.pso.eps_delta) == (0.1987, 0.3771)           # dihitung ulang, rs_radius 4.0
    assert tuned.env == base.env
    assert dataclasses.replace(tuned.replan, s_rejoin_min=3.0) == base.replan   # beda hanya s_rejoin (user 2026-12-25)


def test_s_rejoin_config_aktif_10_m_dan_naskah_tetap():
    """User 2026-12-25: s_rejoin 10 m di config aktif dan evaluasi ulang; rev14 dan evaluasi pertama tetap 5.14 m."""
    from hapso.params import load_params, planner_config_path
    v = {n: load_params(planner_yaml=planner_config_path(n)) for n in ("rev14", "evaluasi", "tuned", "evaluasi_sr10")}
    assert v["rev14"].s_rejoin == pytest.approx(5.14) and v["evaluasi"].s_rejoin == pytest.approx(5.14)
    assert v["tuned"].s_rejoin == 10.0 and v["evaluasi_sr10"].s_rejoin == 10.0
    assert v["evaluasi_sr10"].search == v["evaluasi"].search and v["evaluasi_sr10"].pso == v["evaluasi"].pso
