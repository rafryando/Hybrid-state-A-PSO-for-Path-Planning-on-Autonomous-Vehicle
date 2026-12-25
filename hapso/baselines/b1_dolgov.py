"""B1: penghalusan jalur Hybrid A* dengan gradien konjugat (Dolgov dkk. 2010), suku Voronoi tidak dipakai.

Variabel = posisi titik P0 tiap ~1 m per blok mode; ujung
blok beku dan heading ujung ikut suku kelengkungan (belokan antara heading ujung dan ruas pertama/terakhir). Objektif:
    w_o sum max(0, d_o - EDT(x_i))^2 + w_k sum max(0, |dphi_i|/|dx_i| - f_k kappa_max)^2 + w_s sum |dx_{i+1} - dx_i|^2
Titik di sekitar sampel yang bertabrakan dikembalikan ke posisi P0 lalu dihaluskan ulang (penjangkaran, seperti
di makalah). Hasilnya menjadi spline kubik terjepit dan melewati pembentuk jalur dan validator yang sama.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.optimize import minimize

from hapso.baselines.common import spline_part
from hapso.path.builder import rebuild
from hapso.search.hybrid_astar import clearance

WEIGHTS = (1.0, 100.0, 1.0, 0.7)       # (w_o, w_k, w_s, f_k) bawaan; f_k < 1: cadangan untuk lonjakan spline; nilai terkunci ada di configs/planner_evaluasi.yaml
SPACING = 1.0                          # m


def _edt_grad(gm, x, y):
    """EDT bilinear dan gradiennya di titik dunia."""
    E, r = gm.edt(), gm.resolution
    h, w = E.shape
    u = np.clip((x - gm.origin[0]) / r - 0.5, 0, w - 1.001)
    v = np.clip((y - gm.origin[1]) / r - 0.5, 0, h - 1.001)
    c, q = u.astype(int), v.astype(int)
    a, b = u - c, v - q
    e00, e01, e10, e11 = E[q, c], E[q, c + 1], E[q + 1, c], E[q + 1, c + 1]
    d = (1 - b) * ((1 - a) * e00 + a * e01) + b * ((1 - a) * e10 + a * e11)
    gx = ((1 - b) * (e01 - e00) + b * (e11 - e10)) / r
    gy = ((1 - a) * (e10 - e00) + a * (e11 - e01)) / r
    return d, gx, gy


def objective(pts, P, gm, w, ends=None):
    """Nilai dan gradien terhadap semua titik [n, 2]. ends = (arah gerak awal, arah gerak akhir) atau None."""
    wo, wk, ws, fk = w
    g = np.zeros_like(pts)
    d_o = P.env.rho + P.env.d_safe
    d, gx, gy = _edt_grad(gm, pts[:, 0], pts[:, 1])
    m = np.maximum(0.0, d_o - d)
    m[[0, -1]] = 0.0
    f = wo * float((m ** 2).sum())
    g[:, 0] -= 2 * wo * m * gx
    g[:, 1] -= 2 * wo * m * gy
    D = np.diff(pts, axis=0)                                   # dx_i
    S = np.diff(D, axis=0)
    f += ws * float((S ** 2).sum())
    g[2:] += 2 * ws * S
    g[1:-1] -= 4 * ws * S
    g[:-2] += 2 * ws * S
    L2 = np.maximum((D ** 2).sum(axis=1), 1e-12)
    L = np.sqrt(L2)
    phi = np.arctan2(D[:, 1], D[:, 0])
    dphi = (np.diff(phi) + math.pi) % (2 * math.pi) - math.pi
    kap = np.abs(dphi) / L[:-1]
    ex = np.maximum(0.0, kap - fk * P.kappa_max)
    if ex.any():
        f += wk * float((ex ** 2).sum())
        a = 2 * wk * ex                                        # df/dkappa
        s = np.sign(dphi) / L[:-1]
        gD = np.zeros_like(D)
        rot = np.c_[-D[:, 1], D[:, 0]] / L2[:, None]           # dphi/dD
        gD[1:] += (a * s)[:, None] * rot[1:]
        gD[:-1] -= (a * s)[:, None] * rot[:-1]
        gD[:-1] -= (a * kap / L2[:-1])[:, None] * D[:-1]
        g[1:] += gD
        g[:-1] -= gD
    if ends is not None:                                       # kelengkungan ujung ~ 2 |belokan| / panjang ruas
        for j, a0, sg in ((0, ends[0], 1.0), (len(D) - 1, ends[1], -1.0)):
            turn = sg * ((phi[j] - a0 + math.pi) % (2 * math.pi) - math.pi)
            e = 2 * abs(turn) / L[j] - fk * P.kappa_max
            if e > 0:
                f += wk * e * e
                gj = 2 * wk * e * (2 * np.sign(turn) * sg / L[j] * np.array([-D[j, 1], D[j, 0]]) / L2[j]
                                   - 2 * abs(turn) / (L[j] * L2[j]) * D[j])
                g[j + 1] += gj
                g[j] -= gj
    return f, g


def _smooth_block(p0, a, b, P, gm, w, rounds):
    s = p0.s[a:b + 1]
    n = int(round((s[-1] - s[0]) / SPACING)) + 1
    if n < 4:
        return p0.slice(a, b + 1)                              # blok pendek (manuver) diambil dari P0
    idx = a + np.searchsorted(s, np.linspace(s[0], s[-1], n))
    idx[-1] = b
    base = np.column_stack([p0.x[idx], p0.y[idx]])
    sigma, mu = int(p0.sigma[a]), int(p0.mu[a])
    rev = math.pi if sigma < 0 else 0.0
    t0, t1 = float(p0.theta[a]) + rev, float(p0.theta[b]) + rev
    free = np.ones(n, bool)
    free[[0, -1]] = False
    pts = base.copy()
    for _ in range(rounds):
        def fun(v):
            q = pts.copy()
            q[free] = v.reshape(-1, 2)
            f, g = objective(q, P, gm, w, (t0, t1))
            return f, g[free].ravel()
        if free.any():
            res = minimize(fun, pts[free].ravel(), jac=True, method="CG", options={"maxiter": 300, "gtol": 1e-4})
            pts[free] = res.x.reshape(-1, 2)
        part = spline_part(pts, t0, t1, mu, sigma, P, gm.version)
        bad = clearance(gm, part.x, part.y, part.theta, P.env.circle_x, P.env.rho) < P.env.d_margin
        if not bad.any() or not free.any():
            break
        B = np.column_stack([part.x[bad], part.y[bad]])
        near = np.hypot(pts[:, None, 0] - B[None, :, 0], pts[:, None, 1] - B[None, :, 1]).min(axis=1) <= 1.5 * SPACING
        if not (near & free).any():
            break
        free &= ~near
        pts[~free] = base[~free]
    return part


def smooth(p0, P, gm, weights=None, rounds=6):
    """Path B1 dari P0 Hybrid A*."""
    w = tuple(weights or WEIGHTS)
    e = np.r_[0, np.flatnonzero(np.diff(p0.mu) != 0) + 1, len(p0)]
    parts = [_smooth_block(p0, int(a), int(min(b, len(p0) - 1)), P, gm, w, rounds) for a, b in zip(e[:-1], e[1:])]
    parts = [q.slice(0, len(q) - 1) if j < len(parts) - 1 else q for j, q in enumerate(parts)]
    return rebuild(parts, P, gm.version, "mixed")
