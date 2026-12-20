"""Kinematika 4WIS: Pers. 2.5 (pose) dan Pers. 2.6 (sudut roda), kecepatan roda dengan offset e."""
from __future__ import annotations

import numpy as np

from hapso.geometry import wrap_angle


def pose_derivative(theta, u, v, r):
    """Pers. 2.5: turunan (x, y, theta) dari kecepatan badan (u, v, r)."""
    c, s = np.cos(theta), np.sin(theta)
    return u * c - v * s, u * s + v * c, r


def integrate_arc(x, y, theta, kappa, s, sigma=1, beta=0.0):
    """Pose setelah menempuh panjang lintasan s (>= 0, skalar atau array) secara eksak.

    sigma = +1 maju, -1 mundur. beta != 0: mode crab (r = 0, arah gerak theta + beta).
    """
    s = np.asarray(s, dtype=float)
    d = sigma * s
    if beta:
        return x + d * np.cos(theta + beta), y + d * np.sin(theta + beta), np.full_like(s, theta) + 0.0
    if abs(kappa) < 1e-12:
        return x + d * np.cos(theta), y + d * np.sin(theta), np.full_like(s, theta) + 0.0
    th = theta + kappa * d
    return (x + (np.sin(th) - np.sin(theta)) / kappa,
            y - (np.cos(th) - np.cos(theta)) / kappa,
            th)


def wheel_steering_angles(u, v, r, axes):
    """Pers. 2.6: delta_i = atan2(v + r x_i, u - r y_i) untuk setiap sumbu kemudi (x_i, y_i).

    Mengembalikan array [..., 4] (sebelum pemilihan cabang delta / delta + pi).
    """
    ax = np.asarray(axes, dtype=float)
    u, v, r = (np.asarray(a, dtype=float)[..., None] for a in (u, v, r))
    return np.arctan2(v + r * ax[:, 0], u - r * ax[:, 1])


def steering_from_kappa(kappa, axes):
    """Mode busur (v = 0, r = u kappa): sudut roda hanya fungsi kappa, sama untuk maju dan mundur."""
    return wheel_steering_angles(1.0, 0.0, kappa, axes)


def select_branch(delta, delta_prev, delta_max):
    """Pilih delta atau delta + pi (putaran roda dibalik) yang meminimalkan |delta - delta_prev|
    dan memenuhi |delta| <= delta_max. Mengembalikan (delta_terpilih, flip); NaN bila tidak ada."""
    delta = np.asarray(delta, dtype=float)
    cand = np.stack([wrap_angle(delta), wrap_angle(delta + np.pi)])
    ok = np.abs(cand) <= delta_max + 1e-9
    cost = np.where(ok, np.abs(cand - np.asarray(delta_prev, dtype=float)), np.inf)
    pick = np.argmin(cost, axis=0)
    chosen = np.take_along_axis(cand, pick[None], 0)[0]
    chosen = np.where(np.isfinite(np.min(cost, axis=0)), chosen, np.nan)
    return chosen, pick == 1


def wheel_speeds(u, v, r, delta, delta_dot, axes, e, wheel_radius):
    """Kecepatan sudut roda (rad/s, bertanda) untuk tiap roda.

    Pusat roda = sumbu kemudi + e ke luar, tegak lurus arah roda. Kecepatan pusat roda
    sepanjang arah roda = d . V_sumbu -/+ e (r + delta_dot) (kiri -, kanan +).
    """
    ax = np.asarray(axes, dtype=float)
    u, v, r, dd = (np.asarray(a, dtype=float)[..., None] for a in (u, v, r, delta_dot))
    delta = np.asarray(delta, dtype=float)
    vx = u - r * ax[:, 1]
    vy = v + r * ax[:, 0]
    along = np.cos(delta) * vx + np.sin(delta) * vy
    side = np.where(ax[:, 1] > 0, -1.0, 1.0)
    return (along + side * e * (r + dd)) / wheel_radius
