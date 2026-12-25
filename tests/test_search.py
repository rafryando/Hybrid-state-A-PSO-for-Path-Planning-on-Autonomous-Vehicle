import math

import numpy as np
import pytest

from hapso.env.grid_map import GridMap
from hapso.params import load_params
from hapso.search import reeds_shepp as rs
from hapso.search.heuristic import HolonomicHeuristic
from hapso.search.hybrid_astar import HybridAStar
from hapso.search.primitives import PrimitiveSet


@pytest.fixture(scope="module")
def P():
    return load_params()


def box(w, h, res=0.2):
    g = np.zeros((int(h / res), int(w / res)), np.int8)
    g[0] = g[-1] = 1
    g[:, 0] = g[:, -1] = 1
    return GridMap(g, res, (0.0, 0.0))


def end_pose(segs):
    return segs[-1].end()


# ------------------------------------------------------------------ Reeds-Shepp
def test_rs_lurus_setengah_lingkaran_simetri():
    R = 3.0
    assert rs.length((0, 0, 0), (10, 0, 0), R) == pytest.approx(10)
    assert rs.length((0, 0, 0), (0, 2 * R, math.pi), R) == pytest.approx(math.pi * R)
    assert rs.length((0, 0, 0), (-10, 0, 0), R) == pytest.approx(10)          # mundur lurus
    rng = np.random.default_rng(0)
    for _ in range(200):
        x, y, p = rng.uniform(-12, 12), rng.uniform(-12, 12), rng.uniform(-3, 3)
        L = rs.length((0, 0, 0), (x, y, p), R)
        assert rs.length((0, 0, 0), (x, -y, -p), R) == pytest.approx(L)        # cermin
        assert rs.length((0, 0, 0), (-x, y, -p), R) == pytest.approx(L)        # balik waktu
        n, words = rs.shortest((0, 0, 0), (x, y, p), R)
        _, end = rs.segments((0, 0, 0), words, R)
        assert end[:2] == pytest.approx((x, y), abs=1e-7)
        assert math.cos(end[2] - p) == pytest.approx(1, abs=1e-9)


# ------------------------------------------------------------------ primitif
def test_transisi_kemudi(P):
    ps = PrimitiveSet(P)
    assert not ps.allowed[2, 4] and not ps.allowed[2, 0]     # 0 -> +-kappa_max ditolak (15.1 > 9)
    assert ps.allowed[2, 3] and ps.allowed[3, 4]              # 7.0 dan 8.1 derajat lolos
    assert not ps.allowed[1, 3]                               # -kmax/2 -> +kmax/2 ditolak
    succ = ps.successors("F", 2)
    assert {(p.mode, p.ikappa) for p in succ} >= {("F", 1), ("F", 2), ("F", 3), ("R", 0), ("R", 4)}
    assert ("F", 4) not in {(p.mode, p.ikappa) for p in succ}
    assert all(np.diff(np.r_[0, np.hypot(p.local[:, 0], p.local[:, 1])]).max() <= P.env.r_m / 2 + 1e-9
               for p in ps.prims)                             # interval cek tabrakan <= r_m/2
    assert ps.all_arc and not PrimitiveSet(P, ("F", "R", "C")).all_arc


# ------------------------------------------------------------------ Hybrid A*
def test_peta_kosong_lurus_analitik(P):
    gm = box(40, 20)
    r = HybridAStar(P, gm).search((5, 10, 0), (30, 10, 0))
    assert r.success and r.analytic and r.cost == pytest.approx(25)
    assert end_pose(r.segments)[:2] == pytest.approx((30, 10))


def test_belokan_90_derajat_koridor(P):
    g = np.ones((150, 150), np.int8)
    g[10:60, 10:140] = 0        # koridor mendatar 10 m
    g[10:140, 90:140] = 0       # koridor tegak 10 m
    gm = GridMap(g, 0.2, (0, 0))
    goal = (23.0, 22.0, math.pi / 2)
    r = HybridAStar(P, gm).search((5.0, 7.0, 0.0), goal, max_expansions=20000)
    assert r.success, r.reason
    x, y, th = end_pose(r.segments)
    assert math.hypot(x - goal[0], y - goal[1]) <= P.env.r_m
    assert abs(math.remainder(th - goal[2], 2 * math.pi)) <= P.search.eps_theta


def test_celah_sempit_sesuai_d_margin(P):
    a = HybridAStar(P, box(20, 12))
    # pose di tengah celah: lebar celah 2(rho + d_margin) + 0.4 lolos, 2(rho + d_margin) - 0.4 ditolak
    for gap, ok in ((2 * (0.89 + 0.3) + 0.4, True), (2 * (0.89 + 0.3) - 0.4, False)):
        g = np.zeros((60, 100), np.int8)
        g[0] = g[-1] = 1
        lo, hi = int((6 - gap / 2) / 0.2), int(math.ceil((6 + gap / 2) / 0.2))
        g[:lo, 45:55] = 1
        g[hi:, 45:55] = 1
        gm = GridMap(g, 0.2, (0, 0))
        a = HybridAStar(P, gm)
        assert (a.pose_clear(10.0, 6.0, 0.0) >= P.env.d_margin) == ok
        r = a.search((3.0, 6.0, 0.0), (17.0, 6.0, 0.0), max_expansions=3000)
        assert r.success == ok, r.reason


def test_heuristik_tidak_melebihi_biaya(P):
    gm = box(40, 30)
    a = HybridAStar(P, gm)
    rng = np.random.default_rng(3)
    for _ in range(5):
        s = (rng.uniform(5, 12), rng.uniform(8, 22), rng.uniform(-3, 3))
        g = (rng.uniform(26, 34), rng.uniform(8, 22), rng.uniform(-3, 3))
        hh = HolonomicHeuristic(gm, g[:2], P.inflation_radius, P.search.h_factor)
        h0 = max(float(hh([s[0]], [s[1]])[0]), rs.length(s, g, P.vehicle.R_min))
        r = a.search(s, g, heuristic=hh, max_expansions=5000)
        assert r.success
        assert h0 <= r.cost + 1e-6


def test_tujuan_tertutup_dan_waktu(P):
    gm = box(40, 20)
    gm.grid[:, 100] = 1                       # dinding penuh
    r = HybridAStar(P, gm).search((5, 10, 0), (30, 10, 0))
    assert not r.success and r.reason == "unreachable"
    import time
    gm2 = box(40, 20)
    gm2.grid[30:, 100] = 1                     # ada celah: pencarian berjalan, dipotong batas waktu
    gm2.grid[:30, 100] = 0
    r = HybridAStar(P, gm2).search((5, 15, math.pi), (30, 15, math.pi), deadline=time.perf_counter() + 0.05)
    assert r.success or r.reason == "timeout"


def test_rs_radius_sambungan_analitik():
    """rs_radius > R_min membatasi kelengkungan sambungan Reeds-Shepp; default = R_min; < R_min ditolak."""
    import dataclasses as dc

    import numpy as np
    import pytest

    from hapso.env.grid_map import GridMap
    from hapso.params import load_params
    from hapso.search.hybrid_astar import HybridAStar

    P = load_params()
    g = np.ones((200, 200), np.int8)
    g[5:195, 5:195] = 0
    gm = GridMap(g, 0.2, (0.0, 0.0))
    for R, want in ((None, P.vehicle.R_min), (4.0, 4.0)):
        Q = dc.replace(P, search=dc.replace(P.search, rs_radius=R))
        res = HybridAStar(Q, gm).search((10.0, 10.0, 0.0), (25.0, 28.0, 1.5))
        ks = [abs(s.kappa) for s in res.segments if s.src == "rs"]
        assert res.success and max(ks) == pytest.approx(1 / want)
    with pytest.raises(ValueError):
        HybridAStar(dc.replace(P, search=dc.replace(P.search, rs_radius=2.0)), gm)
