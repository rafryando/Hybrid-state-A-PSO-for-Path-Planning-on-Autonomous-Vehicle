"""Pembentuk jalur lima langkah (Subbab 3.2.2.5), Delta s = 0.05 m."""
from __future__ import annotations

import math

import numpy as np

from hapso.path.path import MODE_CODE, Path
from hapso.vehicle.kinematics import integrate_arc, select_branch, steering_from_kappa, wheel_speeds


def wheel_angles(kappa, mu, P):
    """Sudut roda mentah (sebelum pilih cabang): busur dari kappa (Pers. 2.6), crab = beta."""
    vp = P.vehicle
    d = steering_from_kappa(np.asarray(kappa, float), vp.steer_axes)
    crab = np.asarray(mu) == MODE_CODE["C"]
    d[crab] = vp.crab_beta
    return d


def finalize(s, x, y, theta, kappa, mu, sigma, P, source, map_version=0, seg=None, force_stop=None):
    """Langkah 3-5: sudut roda + pilihan cabang, mode/arah/tanda henti, kecepatan roda pada u_ref."""
    vp = P.vehicle
    n = len(s)
    raw = wheel_angles(kappa, mu, P)
    delta = np.empty_like(raw)
    prev = np.zeros(4)
    for k in range(n):                                   # langkah 3: delta atau delta + pi
        delta[k], _ = select_branch(raw[k], prev, vp.delta_max)
        prev = delta[k]
    stop = np.zeros(n, dtype=bool)                       # langkah 4: tanda henti
    stop[-1] = True
    if n > 1:
        jump = np.abs(np.diff(delta, axis=0)).max(axis=1) > P.steer_step_max + 1e-9
        change = (np.diff(mu) != 0) | (np.diff(sigma) != 0) | jump
        stop[1:] |= change
    if force_stop is not None:
        stop |= force_stop
    # langkah 5: omega pada u_ref dengan offset e; delta_dot dari perubahan delta antar sampel
    u = sigma * vp.u_ref
    crab = mu == MODE_CODE["C"]
    ub = np.where(crab, u * math.cos(vp.crab_beta), u)
    vb = np.where(crab, u * math.sin(vp.crab_beta), 0.0)
    r = np.where(crab, 0.0, u * kappa)
    ddot = np.zeros(n)
    if n > 1:
        ds = np.maximum(np.diff(s), 1e-9)
        step = np.abs(np.diff(delta, axis=0)).max(axis=1)
        if seg is not None:
            # jalur primitif: perubahan sudut roda tersebar sepanjang satu primitif (s_p / u_ref)
            rate = step / P.s_p * vp.u_ref
        else:
            rate = step / ds * vp.u_ref
        ddot[1:] = np.where(stop[1:], 0.0, rate)
    omega = wheel_speeds(ub, vb, r, delta, ddot, vp.steer_axes, vp.e, vp.wheel_radius)
    return Path(np.asarray(s, float), np.asarray(x, float), np.asarray(y, float), np.asarray(theta, float),
                np.asarray(kappa, float), np.asarray(mu, int), np.asarray(sigma, int), stop, delta, omega,
                source, map_version, seg)


def from_segments(segments, P, map_version=0) -> Path:
    """Jalur berbasis primitif (P0, sambungan Reeds-Shepp). Langkah 1-2: sampel tiap Delta s."""
    ds = P.ds
    cols = {k: [] for k in ("x", "y", "theta", "kappa", "mu", "sigma", "seg", "s")}
    s0 = 0.0
    for i, sg in enumerate(segments):
        n = max(1, math.ceil(sg.length / ds - 1e-9))
        d = np.arange(n) * (sg.length / n)
        x, y, th = integrate_arc(sg.x, sg.y, sg.theta, sg.kappa, d, sg.sigma, sg.beta)
        for k, v in (("x", x), ("y", y), ("theta", th), ("s", s0 + d)):
            cols[k].append(np.atleast_1d(v))
        for k, v in (("kappa", sg.kappa), ("mu", MODE_CODE[sg.mode]), ("sigma", sg.sigma), ("seg", i)):
            cols[k].append(np.full(n, v))
        s0 += sg.length
    last = segments[-1]
    ex, ey, et = last.end()
    for k, v in (("x", ex), ("y", ey), ("theta", et), ("s", s0), ("kappa", last.kappa),
                 ("mu", MODE_CODE[last.mode]), ("sigma", last.sigma), ("seg", len(segments) - 1)):
        cols[k].append(np.array([v]))
    c = {k: np.concatenate(v) for k, v in cols.items()}
    return finalize(c["s"], c["x"], c["y"], c["theta"], c["kappa"], c["mu"], c["sigma"], P,
                    "primitive", map_version, c["seg"].astype(int))
