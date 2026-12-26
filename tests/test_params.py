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


def test_config_tuned_hanya_beda_di_baris_tuning():
    from hapso.params import load_params, planner_config_path
    base = load_params(planner_yaml=planner_config_path("rev14"))
    tuned = load_params(planner_yaml=planner_config_path("tuned"))
    assert (base.search.h_weight, base.search.h_factor) == (1.0, 0.92)       # naskah rev14
    assert (tuned.search.h_weight, tuned.search.h_factor) == (2.0, 1.0)
    assert (base.search.rs_radius, base.pso.node_spacing_max) == (None, 5.0)
    assert (tuned.search.rs_radius, tuned.pso.node_spacing_max) == (4.0, 3.0)
    assert (tuned.pso.eps_S, tuned.pso.eps_delta) == (0.1987, 0.3771)           # dihitung ulang, rs_radius 4.0
    assert tuned.env == base.env
    aktif = dict(s_rejoin_ref="akhir", s_rejoin_min=6.0, rejoin_ke_tujuan=True, r8="P>B5", r8_n_max=10000, b5={"lookahead": 2.25, "w_dist": 0.2})
    assert tuned.replan == dataclasses.replace(base.replan, **aktif)            # RP2-B dan rantai R8 (user 2026-12-26)


def test_config_aktif_rp2b_dan_config_eksperimen_tetap():
    """User 2026-12-26: RP2-B dan rantai R8 hanya di config aktif; config naskah dan config evaluasi yang terkunci tidak berubah."""
    from hapso.params import load_params, planner_config_path
    v = {n: load_params(planner_yaml=planner_config_path(n)) for n in ("rev14", "evaluasi", "tuned", "evaluasi_sr10")}
    assert v["rev14"].s_rejoin == pytest.approx(5.14) and v["evaluasi"].s_rejoin == pytest.approx(5.14)
    assert v["tuned"].s_rejoin == 6.0 and v["evaluasi_sr10"].s_rejoin == 10.0
    assert all(v[n].replan.r8 == "P" and v[n].replan.s_rejoin_ref == "awal" and v[n].replan.b5 == {} for n in ("rev14", "evaluasi", "evaluasi_sr10"))
    assert v["evaluasi_sr10"].search == v["evaluasi"].search and v["evaluasi_sr10"].pso == v["evaluasi"].pso


def test_config_final_gabungan_config_evaluasi_dan_replan_aktif():
    """Metode final: pencarian, PSO, bobot, dan epsilon dari config evaluasi terkunci; perencanaan ulang sama dengan config aktif."""
    from hapso.experiments.runner import baseline_config
    from hapso.params import load_params, planner_config_path
    f, e, t = (load_params(planner_yaml=planner_config_path(n)) for n in ("final", "evaluasi", "tuned"))
    assert (f.env, f.search, f.pso, f.vehicle) == (e.env, e.search, e.pso, e.vehicle) and f.replan == t.replan
    assert baseline_config("final") == baseline_config("pembanding")


def test_default_aplikasi_adalah_config_yang_dievaluasi(monkeypatch):
    """User 2026-12-26: tanpa --config, aplikasi memakai metode final yang dievaluasi (bukan tuned dan bukan rev14)."""
    from hapso.params import load_params, planner_config_path, planner_name
    monkeypatch.delenv("HAPSO_PLANNER")
    assert planner_name() == "final"
    P = load_params()
    assert P == load_params(planner_yaml=planner_config_path("final"))
    assert (P.pso.weights, P.pso.eps_S, P.pso.eps_delta) == ({"L": 0.2, "C": 0.4, "S": 0.2, "D": 0.2}, 0.1727, 0.333)
    monkeypatch.setenv("HAPSO_PLANNER", "tuned")                                # config lama tetap bisa dipilih
    assert load_params() == load_params(planner_yaml=planner_config_path("tuned")) != P
