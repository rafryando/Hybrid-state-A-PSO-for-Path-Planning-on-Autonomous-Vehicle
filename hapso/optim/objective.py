"""Fungsi objektif Pers. 3.4 dan ukuran pelanggaran V (feasibility-first)."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from hapso.search.hybrid_astar import clearance
from hapso.vehicle.kinematics import steering_from_kappa


@dataclass
class Components:
    """Suku J tanpa bobot. Array per partikel (atau skalar untuk satu kurva)."""
    length: np.ndarray
    clear: np.ndarray       # sum max(0, d_safe - d_k)^2
    smooth: np.ndarray      # sum (dkappa/ds)^2 ds
    steer: np.ndarray       # sum_i sum (ddelta_i/ds)^2 ds
    n: np.ndarray           # jumlah interval sampel
    viol: np.ndarray        # V

    def __add__(self, o):
        return Components(*(getattr(self, f) + getattr(o, f) for f in self.__dataclass_fields__))


def block_components(x, y, kappa, theta, P, gm, primitive=False):
    """Suku J untuk satu blok mode. x, y, kappa, theta berbentuk [..., n] (n sampel).
    primitive=True: blok P0 yang sudah lolos uji laju kemudi per primitif, suku laju di V dilewati."""
    vp, env = P.vehicle, P.env
    ds = np.hypot(np.diff(x, axis=-1), np.diff(y, axis=-1))
    dsafe = np.maximum(ds, 1e-9)
    d = clearance(gm, x, y, theta, env.circle_x, env.rho)
    delta = steering_from_kappa(kappa, vp.steer_axes)                 # [..., n, 4]
    dk = np.diff(kappa, axis=-1)
    dd = np.diff(delta, axis=-2)
    clear = (np.maximum(0.0, env.d_safe - d) ** 2).sum(axis=-1)
    smooth = (dk ** 2 / dsafe).sum(axis=-1)
    steer = (dd ** 2 / dsafe[..., None]).sum(axis=(-1, -2))
    rate = vp.u_ref * np.abs(dd).max(axis=-1) / dsafe
    viol = (np.maximum(0.0, env.d_margin - d).sum(axis=-1)
            + (np.maximum(0.0, np.abs(kappa) - P.kappa_max) / P.kappa_max).sum(axis=-1)
            + (0.0 if primitive else (np.maximum(0.0, rate - vp.delta_dot_max) / vp.delta_dot_max).sum(axis=-1)))
    bad = ~np.isfinite(x).all(axis=-1) | ~np.isfinite(kappa).all(axis=-1)
    viol = np.where(bad, np.inf, viol)
    return Components(ds.sum(axis=-1), clear, smooth, steer, np.full(np.shape(clear), ds.shape[-1]), viol)


@dataclass(frozen=True)
class Normalizer:
    """Skala dari P0 instans yang sama (Pers. 3.4)."""
    length0: float
    smooth0: float
    steer0: float
    d_safe: float
    eps_S: float
    eps_delta: float
    w: dict

    def J(self, c: Components):
        w = self.w
        return (w["L"] * c.length / self.length0
                + w["C"] * c.clear / (c.n * self.d_safe ** 2)
                + w["S"] * c.smooth / max(self.smooth0, self.eps_S)
                + w["D"] * c.steer / max(self.steer0, self.eps_delta))


def path_components(path, P, gm):
    """Suku J sebuah Path (P0 atau G) per blok mode; lompatan di titik ganti mode tidak dihitung."""
    blocks = np.flatnonzero(np.diff(path.mu) != 0) + 1
    edges = np.r_[0, blocks, len(path)]
    total = None
    for a, b in zip(edges[:-1], edges[1:]):
        if b - a < 2:
            continue
        prim = path.seg is not None and bool((path.seg[a:b] >= 0).all())
        c = block_components(path.x[a:b], path.y[a:b], path.kappa[a:b], path.theta[a:b], P, gm, prim)
        total = c if total is None else total + c
    return total


def normalizer_from_p0(p0_path, P, gm, weights=None):
    c = path_components(p0_path, P, gm)
    return Normalizer(float(c.length), float(c.smooth), float(c.steer), P.env.d_safe,
                      P.pso.eps_S, P.pso.eps_delta, dict(weights or P.pso.weights))


def epsilon_from_tuning(values):
    """epsilon = 1% median nilai bukan nol komponen itu pada P0 set tuning."""
    v = np.asarray(values, dtype=float)
    v = v[v > 0]
    return 0.01 * float(np.median(v)) if len(v) else 0.0


def better(a, b):
    """Feasibility-first: a = (layak, J, V). True bila a lebih baik dari b."""
    fa, Ja, Va = a
    fb, Jb, Vb = b
    if fa != fb:
        return fa
    return Ja < Jb if fa else Va < Vb
