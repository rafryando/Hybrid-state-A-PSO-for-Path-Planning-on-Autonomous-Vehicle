import math

import numpy as np
import pytest

from hapso.params import load_params
from hapso.vehicle.footprint import circle_centers, footprint_polygons, required_radius, wheel_local
from hapso.vehicle.kinematics import (integrate_arc, pose_derivative, select_branch,
                                      steering_from_kappa, wheel_speeds, wheel_steering_angles)

ANG = 0.05   # derajat
DIST = 0.002  # meter


@pytest.fixture(scope="module")
def P():
    return load_params()


def fl(P, kappa):
    return math.degrees(steering_from_kappa(kappa, P.vehicle.steer_axes)[0])


def test_sudut_roda_depan_kiri(P):
    k = P.kappa_max
    assert fl(P, k) == pytest.approx(15.1, abs=ANG)
    assert fl(P, k / 2) - fl(P, 0) == pytest.approx(7.0, abs=ANG)
    assert fl(P, k) - fl(P, k / 2) == pytest.approx(8.1, abs=ANG)
    step = math.degrees(P.steer_step_max)
    assert step == pytest.approx(9.0)
    assert fl(P, k) - fl(P, 0) > step  # transisi 0 -> kappa_max ditolak
    assert fl(P, k / 2) - fl(P, 0) <= step and fl(P, k) - fl(P, k / 2) <= step


def test_footprint(P):
    vp, cx = P.vehicle, P.env.circle_x
    assert cx == pytest.approx((0.782, -0.075, -0.932))
    assert required_radius(vp, cx, [0] * 4) == pytest.approx(0.844, abs=DIST)
    d = math.radians(15.1)
    assert required_radius(vp, cx, [d] * 4) == pytest.approx(0.885, abs=DIST)
    assert required_radius(vp, cx, [math.radians(30)] * 4) == pytest.approx(0.92, abs=0.005)  # naskah: 2 desimal (0.922)
    protrusion = wheel_local(vp, [d] * 4)[0][:, 1].max() - vp.body_width / 2
    assert protrusion == pytest.approx(0.067, abs=DIST)
    # catatan: penutupan sebenarnya (tepi rapat) sedikit di atas rho, lihat ASSUMPTIONS
    assert required_radius(vp, cx, [d] * 4, corners_only=False) == pytest.approx(0.893, abs=DIST)


def test_kecepatan_roda_maks(P):
    vp = P.vehicle
    k = P.kappa_max
    delta = steering_from_kappa(k, vp.steer_axes)
    w = wheel_speeds(vp.u_ref, 0, vp.u_ref * k, delta, 0, vp.steer_axes, vp.e, vp.wheel_radius)
    assert np.abs(w).max() <= vp.omega_max
    # offset e menambah e*r pada roda kanan, mengurangi pada roda kiri
    w0 = wheel_speeds(vp.u_ref, 0, vp.u_ref * k, delta, 0, vp.steer_axes, 0.0, vp.wheel_radius)
    assert (w - w0)[1] == pytest.approx(vp.e * vp.u_ref * k / vp.wheel_radius)


def test_integrasi_busur_eksak(P):
    k = P.kappa_max
    x, y, th = integrate_arc(0, 0, 0, k, np.pi / k)  # setengah lingkaran
    assert (x, y, th) == pytest.approx((0, 2 / k, np.pi), abs=1e-9)
    x, y, th = integrate_arc(0, 0, 0, k, 1.0, sigma=-1)
    assert x < 0 and th < 0
    x, y, _ = integrate_arc(0, 0, 0, 0, 2.0, beta=math.radians(30))  # crab kiri
    assert (x, y) == pytest.approx((2 * math.cos(math.radians(30)), 1.0))
    # turunan Pers. 2.5 konsisten dengan integrasi
    h = 1e-6
    x1, y1, t1 = integrate_arc(0.3, -0.2, 0.7, k, h)
    dx, dy, dt = pose_derivative(0.7, 1.0, 0.0, k)
    assert ((x1 - 0.3) / h, (y1 + 0.2) / h, (t1 - 0.7) / h) == pytest.approx((dx, dy, dt), rel=1e-4)


def test_pemilihan_cabang(P):
    vp = P.vehicle
    raw = wheel_steering_angles(-1.0, 0, -1.0 * P.kappa_max, vp.steer_axes)  # mundur: ~pi
    chosen, flip = select_branch(raw, 0.0, vp.delta_max)
    assert np.all(flip) and np.allclose(chosen, steering_from_kappa(P.kappa_max, vp.steer_axes))
    chosen, _ = select_branch(np.radians(100), np.radians(80), vp.delta_max)
    assert math.degrees(chosen) == pytest.approx(-80)


def test_lingkaran_dan_poligon(P):
    c = circle_centers(np.array([1.0]), np.array([2.0]), np.array([np.pi / 2]), P.env.circle_x)
    assert c[0, 0] == pytest.approx([1.0, 2.782])
    polys = footprint_polygons(0, 0, 0, [0] * 4, P.vehicle)
    assert polys[0].area == pytest.approx(2.57 * 1.455)
