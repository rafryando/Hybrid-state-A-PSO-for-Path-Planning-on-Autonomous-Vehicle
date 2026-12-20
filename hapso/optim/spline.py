"""Spline kubik parametrik terjepit per blok (tangen ujung dari P0), tervektorisasi atas partikel."""
from __future__ import annotations

import math

import numpy as np
from scipy.interpolate import CubicSpline


def chord_param(nodes):
    return np.r_[0.0, np.cumsum(np.hypot(*np.diff(nodes, axis=0).T))]


def sample_block(nodes, t0, t1, sigma, ds, t=None):
    """nodes [..., m, 2] (dimensi depan = partikel). Parameter = panjang tali busur key node dasar
    (t), sama untuk semua partikel. Mengembalikan x, y, theta, kappa berbentuk [..., n]."""
    nodes = np.asarray(nodes, dtype=float)
    batch = nodes.shape[:-2]
    m = nodes.shape[-2]
    if t is None:
        t = chord_param(nodes.reshape(-1, m, 2)[0])
    total = float(t[-1])
    Y = np.moveaxis(nodes.reshape(-1, m, 2), 1, 0).reshape(m, -1)       # [m, B*2]
    nb = Y.shape[1] // 2
    d0 = np.tile([math.cos(t0), math.sin(t0)], nb)
    d1 = np.tile([math.cos(t1), math.sin(t1)], nb)
    cs = CubicSpline(t, Y, bc_type=((1, d0), (1, d1)))
    n = max(2, math.ceil(total / ds) + 1)
    tt = np.linspace(0.0, total, n)
    p, dp, ddp = cs(tt), cs(tt, 1), cs(tt, 2)                            # [n, B*2]
    x, y = p[:, 0::2].T, p[:, 1::2].T
    xd, yd = dp[:, 0::2].T, dp[:, 1::2].T
    xdd, ydd = ddp[:, 0::2].T, ddp[:, 1::2].T
    sp = np.maximum(np.hypot(xd, yd), 1e-9)
    kg = (xd * ydd - yd * xdd) / sp ** 3
    phi = np.arctan2(yd, xd)
    theta = phi + (math.pi if sigma < 0 else 0.0)
    kappa = sigma * kg                     # konvensi kendaraan: dtheta/ds_gerak = sigma * kappa
    shape = batch + (n,)
    return x.reshape(shape), y.reshape(shape), np.unwrap(theta, axis=-1).reshape(shape), kappa.reshape(shape)
