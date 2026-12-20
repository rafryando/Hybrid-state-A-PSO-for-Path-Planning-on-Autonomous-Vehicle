import math

import numpy as np
import pytest

from hapso.env.grid_map import OCCUPIED, GridMap
from hapso.optim.objective import better, epsilon_from_tuning, normalizer_from_p0, path_components
from hapso.optim.pso import RoutePSO, inertia, sobl
from hapso.params import load_params
from hapso.path.builder import from_segments
from hapso.path.validator import validate
from hapso.planner import plan
from hapso.search.hybrid_astar import HybridAStar, Segment


@pytest.fixture(scope="module")
def P():
    return load_params()


@pytest.fixture(scope="module")
def scene(P):
    """Jalan 10 m dengan satu rintangan: P0 Hybrid A* menghindar rapat, PSO punya ruang."""
    g = np.ones((70, 220), np.int8)
    g[10:60, 5:215] = 0
    g[10:30, 95:110] = OCCUPIED            # rintangan di sisi bawah jalan
    gm = GridMap(g, 0.2, (0.0, 0.0))
    res = HybridAStar(P, gm).search((5.0, 4.0, 0.0), (38.0, 4.0, 0.0), max_expansions=40000)
    assert res.success, res.reason
    return gm, from_segments(res.segments, P)


def test_x_nol_adalah_ps(P, scene):
    gm, p0 = scene
    opt = RoutePSO(p0, P, gm, "P", seed=0)
    ps = opt.path([np.zeros_like(x) for x in opt.X])
    for blk in opt.blocks:                                  # P_s melewati semua key node
        for node in blk.nodes:
            assert np.hypot(ps.x - node[0], ps.y - node[1]).min() < P.ds
    feas, J, _ = opt.current()
    assert J == pytest.approx(opt.norm.J(path_components(ps, P, gm)), rel=0.05)
    assert opt.deviation_ps_p0() > 0                        # P_s != P0


def test_pso_tidak_memburuk_dan_deterministik(P, scene):
    gm, p0 = scene
    a = RoutePSO(p0, P, gm, "P", seed=7)
    st = a.run()
    assert st.feasible_ps and st.feasible_g
    assert st.J_g <= st.J_ps + 1e-12
    b = RoutePSO(p0, P, gm, "P", seed=7)
    b.run()
    assert all(np.array_equal(x, y) for x, y in zip(a.X, b.X))
    c = RoutePSO(p0, P, gm, "B3", seed=7)
    c.run()
    assert c.stats.J_g <= c.stats.J_ps + 1e-12


def test_sobl_dan_inersia(P):
    X = np.array([[0.5, -1.0, 1.2]])
    r = np.array([[0.8]])
    assert np.allclose(sobl(X, r, -1.5, 1.5), -0.8 * X)
    assert np.allclose(sobl(np.array([[1.0]]), np.array([[2.0]]), -1.5, 1.5), -1.5)  # dipotong
    q = P.pso
    rng = np.random.default_rng(0)
    assert inertia("B3", 0, q.K_max, q, rng) == pytest.approx(0.9)
    assert inertia("B3", q.K_max, q.K_max, q, rng) == pytest.approx(0.4)
    chi = [inertia("P", q.K_max, q.K_max, q, rng) for _ in range(200)]
    lo = 0.9 - 0.5 * math.exp(0.1)
    hi = 0.9 - 0.5 * math.exp(-0.1)
    assert min(chi) >= lo - 1e-12 and max(chi) <= hi + 1e-12


def test_J_berhingga_jalur_lurus(P):
    g = np.zeros((60, 200), np.int8)
    g[0] = g[-1] = OCCUPIED
    gm = GridMap(g, 0.2, (0, 0))
    p0 = from_segments([Segment(5, 6, 0, 0.0, 1, "F", 25.0)], P)
    norm = normalizer_from_p0(p0, P, gm)
    J = norm.J(path_components(p0, P, gm))
    assert math.isfinite(J)
    assert J == pytest.approx(0.25 * 1 + 0.25 * 0 + 0 + 0)      # jalan 12 m: clearance >= d_safe


def test_feasibility_first_dan_epsilon():
    assert better((True, 5.0, 0.0), (False, 0.1, 0.01))
    assert better((True, 1.0, 0.0), (True, 2.0, 0.0))
    assert better((False, 9.0, 0.1), (False, 1.0, 0.2))
    assert epsilon_from_tuning([0, 2.0, 4.0, 6.0]) == pytest.approx(0.04)


def test_pemilihan_kandidat(P, scene):
    gm, p0 = scene
    r = plan(P, gm, (5.0, 4.0, 0.0), (38.0, 4.0, 0.0), method="P", seed=1, max_expansions=40000)
    assert r.status == "OK" and r.path is not None
    assert validate(r.path, P, gm).ok
    assert r.J[r.chosen] == min(r.J[k] for k in ("P0", "G") if r.validation[k].ok)
    b0 = plan(P, gm, (5.0, 4.0, 0.0), (38.0, 4.0, 0.0), method="B0", max_expansions=40000)
    assert b0.chosen == "P0" and b0.g is None


def test_pemilihan_kandidat_config_tuned(scene):
    from hapso.params import planner_config_path
    Pt = load_params(planner_yaml=planner_config_path("tuned"))
    gm, _ = scene
    r = plan(Pt, gm, (5.0, 4.0, 0.0), (38.0, 4.0, 0.0), method="P", seed=1, max_expansions=40000)
    assert r.status == "OK" and validate(r.path, Pt, gm).ok
