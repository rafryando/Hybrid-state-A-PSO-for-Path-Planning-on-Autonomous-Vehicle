"""Fase 7: B1 (Dolgov dkk. 2010) dan B2 (APSO, Huang dkk. 2023)."""
import math

import numpy as np
import pytest

from hapso.baselines import b1_dolgov, b2_apso
from hapso.env.grid_map import GridMap
from hapso.params import load_params, planner_config_path
from hapso.planner import plan
from hapso.search.hybrid_astar import HybridAStar


@pytest.fixture(scope="module")
def P():
    return load_params(planner_yaml=planner_config_path("tuned"))      # P0 rev14 berujung busur kappa_max


@pytest.fixture(scope="module")
def room():
    """Ruang 30 x 20 m dengan satu balok di tengah."""
    g = np.ones((140, 190), np.int8)
    g[20:120, 20:170] = 0
    g[55:85, 85:95] = 1
    gm = GridMap(g, 0.2, (0.0, 0.0))
    gm.edt()
    return gm, (7.0, 13.0, 0.0), (31.0, 14.0, 0.0)


def test_b1_gradien_analitik(P, room):
    gm = room[0]
    rng = np.random.default_rng(0)
    pts = np.c_[np.linspace(8, 30, 23), 14 + rng.normal(0, 0.8, 23)]
    W, ends = (0.2, 100.0, 1.0, 0.85), (1.2, -0.9)
    f, g = b1_dolgov.objective(pts, P, gm, W, ends)
    num = np.zeros_like(pts)
    for i in range(len(pts)):
        for k in range(2):
            a, b = pts.copy(), pts.copy()
            a[i, k] += 1e-6
            b[i, k] -= 1e-6
            num[i, k] = (b1_dolgov.objective(a, P, gm, W, ends)[0]
                         - b1_dolgov.objective(b, P, gm, W, ends)[0]) / 2e-6
    assert np.allclose(g[1:-1], num[1:-1], atol=1e-3 * max(1.0, np.abs(num).max()))


def test_b1_menghaluskan_dan_ujung_tetap(P, room):
    gm, s, g = room
    r = plan(P, gm, s, g, method="B1")
    assert r.status == "OK"
    assert (r.g.x[0], r.g.y[0]) == pytest.approx(s[:2]) and math.hypot(r.g.x[-1] - r.p0.x[-1], r.g.y[-1] - r.p0.y[-1]) < 1e-6
    assert r.J["G"] < r.J["P0"]
    assert r.chosen == "G" and not r.failsafe                          # jalur hasil penghalusan sendiri lolos validator


def test_b1_heading_ujung_blok_terjaga(P, room):
    gm, s, g = room
    r = plan(P, gm, s, g, method="B1")
    for k in (0, -1):
        assert abs(math.remainder(r.g.theta[k] - r.p0.theta[k], 2 * math.pi)) < 1e-6
    near = (r.g.s < 1.5) | (r.g.s > r.g.s[-1] - 1.5)
    assert np.abs(r.g.kappa[near]).max() <= P.kappa_max + 1e-6


def test_search_dipakai_ulang_hasil_sama(P, room):
    gm, s, g = room
    res = HybridAStar(P, gm).search(s, g)
    a, b = plan(P, gm, s, g, method="P", seed=3), plan(P, gm, s, g, method="P", seed=3, search=res)
    assert np.array_equal(a.path.x, b.path.x) and b.t_total > res.time


def test_b2_astar_panjang_optimal_8_tetangga(P, room):
    from hapso.search.heuristic import HolonomicHeuristic
    gm, s, g = room
    A = b2_apso.prepare(P, gm, s, g)
    ref = float(HolonomicHeuristic(gm, g[:2], P.inflation_radius, 1.0)(np.array([s[0]]), np.array([s[1]]))[0])
    assert A.success and A.length == pytest.approx(ref, abs=1e-6)
    assert len(A.nodes) < 12                                            # simpul redundan dibuang


def test_b2_pso_menurunkan_waktu_gerak_dan_seed(P, room):
    gm, s, g = room
    A = b2_apso.prepare(P, gm, s, g)
    a, b = (b2_apso.run(P, gm, s, g, A, seed=1) for _ in range(2))
    assert np.array_equal(a.g.x, b.g.x)
    assert a.pso["T"] <= a.pso["T0"] + 1e-9 and a.pso["feasible"]
    assert "G" in a.validation and (a.status == "OK") == a.validation["G"].ok


def test_b2_tidak_terhubung(P):
    g = np.ones((80, 120), np.int8)
    g[20:60, 20:55] = 0
    g[20:60, 65:100] = 0
    gm = GridMap(g, 0.2, (0.0, 0.0))
    assert not b2_apso.prepare(P, gm, (7.0, 8.0, 0.0), (17.0, 8.0, 0.0)).success
