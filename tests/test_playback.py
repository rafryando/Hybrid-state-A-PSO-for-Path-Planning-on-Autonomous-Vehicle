"""Uji pemutaran visual (hapso/sim/playback.py): laju, titik henti, pembatas, HOLD, dan jam simulasi."""
import math
import random

import numpy as np
import pytest

from hapso.params import load_params
from hapso.path.builder import finalize
from hapso.sim.playback import (ARRIVED, DRIVE, HELD, TURN, Playback, SimClock, load_playback_params, steer_limit)

P = load_params()
PRM = load_playback_params()


def make_path(length=40.0, kappa=lambda s: 0.0 * s, sigma=lambda s: np.ones(len(s), int), seg=None, joint=None, theta0=0.0):
    s = np.arange(0.0, length + 1e-9, 0.05)
    k, sg = np.asarray(kappa(s), float), np.asarray(sigma(s), int)
    d = np.r_[0.0, np.diff(s)] * sg
    th = theta0 + np.cumsum(k * d)
    x, y = np.cumsum(np.cos(th) * d), np.cumsum(np.sin(th) * d)
    mu = np.where(sg > 0, 0, 1)
    return finalize(s, x, y, (th + math.pi) % (2 * math.pi) - math.pi, k, mu, sg, P, "spline", seg=seg,
                    joint=None if joint is None else joint(s))


def drive(pb, dt=1 / 60, t_max=200.0, until=lambda pb: pb.phase == ARRIVED):
    """Rekam (t, s, u, fase) sampai syarat terpenuhi."""
    rec, t = [(0.0, pb.s, pb.u, pb.phase)], 0.0
    while not until(pb) and t < t_max:
        pb.advance(dt)
        t += dt
        rec.append((t, pb.s, pb.u, pb.phase))
    assert t < t_max, "kendaraan tidak pernah sampai"
    return rec


def travel_time(factor, seed=0):
    """Waktu nyata untuk 15 m setelah laju tercapai, dengan interval frame tidak teratur 8-70 ms."""
    pb = Playback(P, make_path(40.0), PRM, u_set=1.5)
    clock, rng, now = SimClock(P, PRM), random.Random(seed), 0.0
    clock.factor = factor
    marks = []
    while pb.phase != ARRIVED:
        dt = rng.uniform(0.008, 0.070)
        now += dt
        s0 = pb.s
        pb.advance(clock.grant(dt, now))
        if pb.u == pytest.approx(1.5) or marks:
            for mark in (3.0, 18.0):
                if s0 < mark <= pb.s:
                    marks.append(now - dt * (pb.s - mark) / (pb.s - s0))
    return marks[1] - marks[0]


@pytest.mark.parametrize("factor, expected", [(1.0, 10.0), (2.0, 5.0), (0.5, 20.0)])
def test_15_m_ditempuh_sesuai_laju_dan_faktor_putar(factor, expected):
    assert travel_time(factor) == pytest.approx(expected, rel=0.02)


def test_posisi_dan_heading_diinterpolasi_di_antara_sampel():
    p = make_path(20.0, kappa=lambda s: np.full(len(s), 0.2), theta0=math.radians(178))       # heading melewati +-180 derajat
    pb = Playback(P, p, PRM, u_set=1.5)
    prev = None
    for _ in range(400):
        pb.advance(1 / 60)
        x, y, th = pb.pose()
        i = min(int(pb.s / 0.05), len(p) - 2)
        f = (pb.s - p.s[i]) / (p.s[i + 1] - p.s[i])
        assert (x, y) == pytest.approx((p.x[i] + f * (p.x[i + 1] - p.x[i]), p.y[i] + f * (p.y[i + 1] - p.y[i])), abs=1e-9)
        if prev is not None:
            assert abs(math.remainder(th - prev, 2 * math.pi)) < 0.02                          # tidak pernah berputar lewat arah panjang
        prev = th


def test_gerak_mundur_memakai_heading_jalur_bukan_arah_gerak():
    pb = Playback(P, make_path(10.0, sigma=lambda s: -np.ones(len(s), int)), PRM, u_set=1.0)
    x0 = pb.pose()[0]
    pb.advance(3.0)
    x, _, th = pb.pose()
    assert x < x0 - 1.0 and th == pytest.approx(0.0)


def test_perubahan_laju_berlaku_saat_berjalan_dengan_percepatan_terbatas():
    pb = Playback(P, make_path(60.0), PRM, u_set=1.5)
    us, t = [pb.u], 0.0
    for k in range(1500):
        if k == 400:
            pb.u_set = 0.4
        if k == 800:
            pb.u_set = 2.0
        pb.advance(0.01)
        us.append(pb.u)
        if k in (399, 799, 1200):
            assert pb.u == pytest.approx({399: 1.5, 799: 0.4, 1200: 2.0}[k], abs=1e-6)
    assert np.abs(np.diff(us)).max() / 0.01 <= PRM.a_max + 1e-6


def cusp_path():
    """Maju 6 m lengkung kiri, lalu mundur 6 m lengkung kanan: satu titik henti dengan sudut roda berubah."""
    return make_path(12.0, kappa=lambda s: np.where(s < 6.0 - 1e-9, 0.25, -0.25), sigma=lambda s: np.where(s < 6.0 - 1e-9, 1, -1))


def test_berhenti_di_titik_henti_lalu_memutar_roda_45_derajat_per_detik():
    p = cusp_path()
    k = int(np.flatnonzero(p.stop)[0])
    pb = Playback(P, p, PRM, u_set=1.5)
    rec = drive(pb, dt=0.01)
    turning = [r for r in rec if r[3] == TURN]
    assert all(r[2] == 0.0 and r[1] == pytest.approx(p.s[k]) for r in turning)
    need = math.degrees(np.abs(p.delta[k] - p.delta[k - 1]).max()) / 45.0
    assert len(turning) * 0.01 == pytest.approx(need, abs=0.03)
    u = np.array([r[2] for r in rec])
    assert np.abs(np.diff(u)).max() / 0.01 <= PRM.a_max * 1.01


@pytest.mark.parametrize("stop_at", [3.0, 6.0, 7.35, 9.95])
def test_perlambatan_ke_titik_henti_tidak_pernah_melebihi_batas(stop_at):
    p = make_path(12.0, sigma=lambda s: np.where(s < stop_at - 1e-9, 1, -1))
    for u in (0.2, 0.73, 1.5, 2.0):
        v = np.array([r[2] for r in drive(Playback(P, p, PRM, u_set=u), dt=0.005)])
        assert np.abs(np.diff(v)).max() / 0.005 <= PRM.a_max + 1e-6


def test_sudut_roda_tidak_berputar_sebelum_berhenti():
    p = cusp_path()
    k = int(np.flatnonzero(p.stop)[0])
    pb = Playback(P, p, PRM, u_set=1.0)
    while pb.phase != TURN:
        pb.advance(0.005)
        if pb.phase == DRIVE:
            assert np.abs(pb.wheels() - p.delta[k - 1]).max() < 1e-9
    while pb.phase == TURN:
        pb.advance(0.005)
    assert pb.wheels() == pytest.approx(p.delta[k], abs=1e-6)


def test_titik_henti_berdekatan_memakai_profil_segitiga():
    p = make_path(12.0, sigma=lambda s: np.where((s > 5.0 - 1e-9) & (s < 5.8 - 1e-9), -1, 1))
    a, b = p.s[np.flatnonzero(p.stop)[:2]]
    rec = drive(Playback(P, p, PRM, u_set=1.5), dt=0.005)
    peak = max(u for _, s, u, _ in rec if a < s < b)
    assert peak == pytest.approx(math.sqrt(PRM.a_max * (b - a)), rel=0.03)              # puncak = akar(a d) < u


def test_batas_laju_yaw_dan_penyebabnya():
    p = make_path(40.0, kappa=lambda s: np.where((s > 15) & (s < 25), 0.322, 0.322 * np.clip(np.minimum(s / 15, (40 - s) / 15), 0, 1)))
    pb = Playback(P, p, PRM, u_set=2.0)
    while pb.s < 20:
        pb.advance(0.01)
    assert pb.u == pytest.approx(0.6 / 0.322, abs=1e-3) and pb.reason() == "dibatasi laju yaw"
    pb.limit = False
    pb.advance(1.0)
    assert pb.u == pytest.approx(2.0) and pb.reason() is None


def test_batas_diantisipasi_sehingga_perlambatan_tidak_melebihi_batas():
    p = make_path(40.0, kappa=lambda s: np.where(s > 20, 0.333, 0.0333 * np.clip(s - 10, 0, 10)))
    pb = Playback(P, p, PRM, u_set=2.0)
    rec = drive(pb, dt=0.01)
    lim = 0.6 / np.maximum(np.interp([r[1] for r in rec], p.s, np.abs(p.kappa)), 1e-9)
    u = np.array([r[2] for r in rec])
    assert (u <= lim + 2e-3).all() and np.abs(np.diff(u)).max() / 0.01 <= PRM.a_max * 1.01


def joint_path(jump_kappa):
    """Dua ruas spline dengan kelengkungan berbeda di sambungan, seperti ujung ruas hasil perencanaan ulang."""
    def joint(s):
        j = np.zeros(len(s), bool)
        j[int(np.searchsorted(s, 20.0 - 1e-9))] = True
        return j
    return make_path(40.0, kappa=lambda s: np.where(s < 20.0 - 1e-9, jump_kappa, 0.0), joint=joint)


def test_sambungan_mengikuti_aturan_validator_bukan_per_sampel():
    p = joint_path(0.17)
    k = 400
    jump = np.abs(p.delta[k] - p.delta[k - 1]).max()
    assert math.radians(5) < jump < P.steer_step_max and not p.stop[k]
    lim = steer_limit(p, P)
    assert lim.min() == pytest.approx(P.vehicle.delta_dot_max * P.s_p / jump)            # disebar sepanjang satu primitif
    assert lim.min() >= P.vehicle.u_ref                                                    # lolos validator berarti tidak dibatasi pada u_ref
    pb = Playback(P, p, PRM, u_set=1.5)
    while pb.s < 25:
        pb.advance(0.01)
        assert pb.s < 1.5 or pb.u == pytest.approx(1.5)


def test_roda_berputar_bertahap_di_sambungan():
    p = joint_path(0.17)
    pb = Playback(P, p, PRM, u_set=1.5)
    prev, t = pb.wheels(), 0.0
    while pb.s < 22:
        pb.advance(0.005)
        w = pb.wheels()
        assert math.degrees(np.abs(w - prev).max()) / 0.005 <= 45.5
        prev = w
    assert np.abs(prev).max() < 1e-9


def test_hold_mengerem_tanpa_lompatan_dan_berhenti_sesuai_jarak_henti():
    pb = Playback(P, make_path(40.0), PRM, u_set=2.0)
    while pb.s < 10:
        pb.advance(0.01)
    s0, step = pb.s, 0.0
    pb.hold()
    while pb.phase != HELD:
        s = pb.s
        pb.advance(0.01)
        step = max(step, pb.s - s)
    assert pb.s - s0 == pytest.approx(P.d_stop, rel=0.01) and step <= 0.0201 and pb.u == 0.0
    pb.advance(5.0)
    assert pb.s - s0 == pytest.approx(P.d_stop, rel=0.01)


def test_jalur_baru_disambung_tanpa_lompatan_posisi():
    p = make_path(40.0, kappa=lambda s: 0.1 * np.sin(s / 5))
    pb = Playback(P, p, PRM, u_set=1.5)
    while pb.s < 9.03:
        pb.advance(1 / 60)
    k_c = 150
    q = p.slice(k_c, len(p))
    q.s = q.s - q.s[0]
    before, u, done, total = pb.pose(), pb.u, pb.travelled, pb.total
    pb.set_path(q, offset=float(p.s[k_c]))
    assert pb.pose() == pytest.approx(before, abs=1e-9) and pb.u == u
    assert pb.travelled == pytest.approx(done) and pb.total == pytest.approx(total)
    tx, ty = pb.trail()
    assert np.hypot(np.diff(tx), np.diff(ty)).max() < 0.06 and (tx[0], ty[0]) == (p.x[0], p.y[0])
    ax, ay = pb.ahead()
    assert (ax[0], ay[0]) == pytest.approx(before[:2]) and (ax[-1], ay[-1]) == (p.x[-1], p.y[-1])


def test_rute_baru_setelah_hold_memutar_roda_dulu():
    pb = Playback(P, make_path(40.0), PRM, u_set=1.0)
    pb.advance(5.0)
    pb.hold()
    pb.advance(5.0)
    assert pb.phase == HELD
    q = make_path(10.0, kappa=lambda s: np.full(len(s), 0.3))
    pb.set_path(q, offset=pb.s)
    assert pb.phase == TURN and pb.u == 0.0
    drive(pb)


def test_jam_ditahan_bila_hasil_belum_siap_dan_diterapkan_tepat_waktu():
    c = SimClock(P, PRM)
    c.factor = 4.0
    c.grant(1.0, 0.0)
    t_det = c.t
    c.begin(now=10.0)
    now = 10.0
    for _ in range(50):                                                                    # 1 s nyata, hasil belum ada
        now += 0.02
        c.grant(0.02, now)
        assert c.t <= t_det + P.replan.t_lat + (now - 10.0) + 1e-9
    assert not c.due()
    c.result(t_rep=0.95)
    while not c.due():
        now += 0.02
        c.grant(0.02, now)
    assert c.t == pytest.approx(t_det + P.replan.t_lat + 0.95, abs=1e-9)
    c.finish()
    assert c.grant(0.02, now) == pytest.approx(0.08)


def test_jam_tidak_melompat_setelah_jendela_macet():
    c = SimClock(P, PRM)
    assert c.grant(5.0, 5.0) == pytest.approx(PRM.dt_max)


def test_parameter_pemutaran():
    assert (PRM.u_min, PRM.u_default, PRM.a_max) == (0.2, 1.5, 1.0)
    assert PRM.factors == (0.25, 0.5, 1.0, 2.0, 4.0) and PRM.u_default <= P.vehicle.u_max
