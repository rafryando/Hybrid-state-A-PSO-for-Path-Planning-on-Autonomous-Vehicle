"""DWA (Fox dkk. 1997) dengan batas kendaraan, dan B5 = Field D* + DWA."""
import math

import numpy as np
import pytest

from hapso.baselines import b5_fd_dwa as b5
from hapso.baselines.dwa import DWA, DWAParams
from hapso.env.grid_map import GridMap
from hapso.params import load_params, planner_config_path
from hapso.search.hybrid_astar import clearance
from hapso.vehicle.kinematics import integrate_arc, steering_from_kappa


@pytest.fixture(scope="module")
def P():
    return load_params(planner_yaml=planner_config_path("tuned"))


def world(blocks=(), w=30.0, h=20.0):
    """Ruang w x h m dengan tepi tertutup 4 m; blok (x0, x1, y0, y1) dalam meter."""
    H, W = int(round((h + 8) / 0.2)), int(round((w + 8) / 0.2))
    g = np.ones((H, W), np.int8)
    g[20:-20, 20:-20] = 0
    for x0, x1, y0, y1 in blocks:
        g[int(y0 / 0.2) + 20:int(y1 / 0.2) + 20, int(x0 / 0.2) + 20:int(x1 / 0.2) + 20] = 1
    gm = GridMap(g, 0.2, (-4.0, -4.0))
    gm.edt()
    return gm


def test_jendela_mematuhi_batas_kendaraan(P):
    d = DWA(P, world(), DWAParams())
    for v0, k0 in ((0.0, 0.0), (0.7, 0.2), (1.5, -1 / 3), (1.5, 1 / 3)):
        v, k = d.window(v0, k0)                                     # [n_v, n_k]
        lim = P.vehicle.delta_dot_max * v * d.q.dt / P.vehicle.u_ref
        dd = np.abs(steering_from_kappa(k, P.vehicle.steer_axes) - steering_from_kappa(k0, P.vehicle.steer_axes)).max(axis=-1)
        assert (dd <= lim + 1e-6).all() and dd.max() > 0.9 * lim.max()         # sampai batas laju kemudi, tidak lebih
        assert (np.abs(k) <= P.kappa_max + 1e-9).all() and v.min() >= 0 and v.max() <= P.vehicle.u_ref + 1e-9
        assert (np.abs(v - v0) <= P.vehicle.a_dec * d.q.dt + 1e-9).all()


def test_berhenti_sebelum_dinding(P):
    """Titik pandu di balik dinding: kendaraan mengerem dan tidak pernah melanggar d_margin."""
    gm = world(blocks=[(14, 16, 0, 20)])
    d, pose, v, k = DWA(P, gm, DWAParams()), (5.0, 10.0, 0.0), 0.0, 0.0
    for _ in range(400):
        c = d.step(pose, v, k, (20.0, 10.0))
        v, k = c if c is not None else (max(0.0, v - P.vehicle.a_dec * d.q.dt), k)
        pose = tuple(float(a) for a in integrate_arc(*pose, k, v * d.q.dt))
        assert float(clearance(gm, [pose[0]], [pose[1]], [pose[2]], P.env.circle_x, P.env.rho)[0]) >= P.env.d_margin
    assert v < 0.05


def cek(P, gm, r, goal):
    from hapso.path.validator import validate
    assert r.status == "OK" and r.validation["G"].ok and validate(r.path, P, gm).ok
    assert math.hypot(r.path.x[-1] - goal[0], r.path.y[-1] - goal[1]) <= P.env.r_m + 1e-6
    assert abs(math.remainder(r.path.theta[-1] - goal[2], 2 * math.pi)) <= P.search.eps_theta + 1e-6


def test_b5_ruang_kosong_dan_heading_tujuan(P):
    gm = world()
    for goal in ((25.0, 14.0, 0.0), (25.0, 13.0, math.radians(30)), (22.0, 5.0, math.radians(-40))):
        r = b5.run(P, gm, (4.0, 10.0, 0.0), goal)
        cek(P, gm, r, goal)
        assert (r.path.sigma > 0).all()


def test_b5_melewati_rintangan_dan_deterministik(P):
    gm, goal = world(blocks=[(13, 16, 5, 13)]), (26.0, 10.0, 0.0)
    a, b = (b5.run(P, gm, (4.0, 10.0, 0.0), goal) for _ in range(2))
    cek(P, gm, a, goal)
    assert np.array_equal(a.path.x, b.path.x) and a.fd["length"] > 22.0 and a.path.length >= 22.0


def test_b5_mundur_saat_terjebak(P):
    """Hidung kendaraan 1 m dari dinding: tidak ada kecepatan maju yang aman, pemulihan mundur dipakai."""
    gm, goal = world(blocks=[(10, 11, 4, 16)]), (22.0, 10.0, 0.0)
    r = b5.run(P, gm, (7.8, 10.0, 0.0), goal)
    assert r.dwa["mundur"] >= 1
    cek(P, gm, r, goal)
    assert (r.path.sigma < 0).any() and r.path.stop[:-1].any()


def test_b5_tujuan_tertutup_tidak_mengirim_jalur(P):
    r = b5.run(P, world(blocks=[(14, 16, 0, 20)]), (4.0, 10.0, 0.0), (26.0, 10.0, 0.0))
    assert r.status == "HOLD" and r.path is None and r.reason == "field_dstar:tidak_terhubung"
