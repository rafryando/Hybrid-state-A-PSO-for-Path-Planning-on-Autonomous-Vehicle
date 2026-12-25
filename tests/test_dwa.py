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


def test_dwa_mundur_mengikuti_garis(P):
    """sigma = -1: bagian belakang diarahkan ke titik pandu; kendaraan yang menyimpang 1 m konvergen ke garis y = 10."""
    d, pose, v, k = DWA(P, world(), DWAParams()), (20.0, 11.0, 0.1), 0.0, 0.0
    for _ in range(100):
        v, k = d.step(pose, v, k, (pose[0] - 3.0, 10.0), -1)
        pose = tuple(float(a) for a in integrate_arc(*pose, k, v * d.q.dt, -1))
    assert pose[0] < 9.0 and abs(pose[1] - 10.0) < 0.05 and abs(pose[2]) < 0.05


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


@pytest.mark.parametrize("sid", ["G2-10%-22", "G3-1.7x-01", "G2-30%-13"])
def test_b5_lintasan_ditempuh_tidak_pernah_melanggar_margin(P, sid):
    """Juga pada lintasan yang gagal: pose berjarak >= d_margin (kecuali sudut sel yang tersentuh < 12.5 mm)."""
    from hapso.experiments import scenarios as S
    gm, s, g, _ = S.instance(next(q for q in S.load(split="tuning") if q["id"] == sid), P)
    r = b5.run(P, gm, s, g)
    d = clearance(gm, r.g.x, r.g.y, r.g.theta, P.env.circle_x, P.env.rho)
    assert (d < P.env.d_margin).mean() < 2e-3 and d.min() >= P.env.d_margin - P.env.r_m / 4      # tali busur sel < 12.5 mm bisa terlewat


def test_mundur_mengikuti_lintasan_yang_baru_ditempuh(P):
    """retrace: busur dibalik dari belakang, panjang terpotong tepat, pose akhir ada di lintasan maju."""
    from hapso.search.hybrid_astar import Segment
    fwd = [Segment(0.0, 0.0, 0.0, 0.0, 1, "F", 1.0)]
    for k in (0.1, 0.25):
        fwd.append(Segment(*fwd[-1].end(), k, 1, "F", 0.5))
    back, left = b5.retrace(fwd, 1.2)
    assert left == pytest.approx(0.0) and sum(q.length for q in back) == pytest.approx(1.2) and all(q.sigma == -1 for q in back)
    assert [q.kappa for q in back] == [0.25, 0.1, 0.0] and back[-1].end() == pytest.approx((0.8, 0.0, 0.0), abs=1e-9)
    assert b5.retrace(fwd, 5.0)[1] == pytest.approx(3.0)


def test_mundur_diperpanjang_bila_terjebak_di_tempat_sama(P):
    st = b5.Backup(2.0)
    assert [st.distance((5.0, 5.0)), st.distance((5.3, 5.0)), st.distance((5.0, 5.2)), st.distance((15.0, 5.0))] == [2.0, 4.0, 8.0, 2.0]


def test_b5_lapisan_global_konsisten_dengan_footprint(P):
    """Celah 2.2 m lolos inflasi 1.03 m tetapi tidak lolos lingkaran footprint (2 x 1.19 m): rute harus lewat celah lebar."""
    gm, goal = world(blocks=[(14, 15, 0, 8.8), (14, 15, 11, 15)]), (26.0, 10.0, 0.0)
    r = b5.run(P, gm, (4.0, 10.0, 0.0), goal)
    p = r.fd["points"]
    assert np.interp(14.5, p[:, 0], p[:, 1]) > 15.0
    cek(P, gm, r, goal)


def test_b5_putar_arah_dekat_dinding(P):
    """Awal menghadap dinding samping, tujuan di belakang: perlu maju-mundur beberapa kali tanpa mengulang tempat yang sama."""
    gm, goal = world(blocks=[(12, 12.6, 0, 20)]), (3.5, 10.0, math.pi)
    r = b5.run(P, gm, (10.0, 10.0, 0.0), goal)
    cek(P, gm, r, goal)


@pytest.mark.parametrize("sid", ["G1-terbuka-04", "G1-terbuka-17", "G1-terbuka-26", "G3-2.0x-08"])
def test_b5_tidak_mengorbit(P, sid):
    """Belok tajam menuju tujuan: tahap akhir mengikuti garis heading tujuan, bukan kembali ke titik pendekatan terus-menerus."""
    from hapso.experiments import scenarios as S
    gm, s, g, _ = S.instance(next(q for q in S.load(split="tuning") if q["id"] == sid), P)
    r = b5.run(P, gm, s, g)
    cek(P, gm, r, g)
    assert np.abs(np.diff(np.unwrap(r.path.theta))).sum() < 3 * math.pi and r.path.length < 2 * r.fd["length"]
