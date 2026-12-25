"""Bersama B1/B2: key node -> spline terjepit -> pembentuk jalur yang sama dengan metode P."""
from __future__ import annotations

import math

import numpy as np

from hapso.optim.spline import chord_param, sample_block
from hapso.path.path import Path


def spline_part(nodes, t0, t1, mu, sigma, P, version):
    """Satu blok mode sebagai Path (disampel tepat tiap Delta s), belum melewati langkah 3-5."""
    x, y, th, k = sample_block(nodes, t0, t1, sigma, P.ds / 4, chord_param(nodes))
    s = np.r_[0.0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    n = max(2, math.ceil(s[-1] / P.ds - 1e-9) + 1)
    su = np.linspace(0, s[-1], n)
    x, y, th, k = (np.interp(su, s, v) for v in (x, y, th, k))
    z = np.zeros((n, 4))
    return Path(su, x, y, (th + math.pi) % (2 * math.pi) - math.pi, k, np.full(n, mu), np.full(n, sigma),
                np.zeros(n, bool), z, z, "spline", version, np.full(n, -1))
