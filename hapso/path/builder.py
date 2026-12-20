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


def primitive_pairs(seg, n):
    """True untuk pasangan sampel (k-1, k) yang keduanya bagian primitif."""
    if seg is None:
        return np.zeros(max(n - 1, 0), dtype=bool)
    seg = np.asarray(seg)
    return (seg[1:] >= 0) & (seg[:-1] >= 0)


def finalize(s, x, y, theta, kappa, mu, sigma, P, source, map_version=0, seg=None, force_stop=None, joint=None):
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
        # bagian primitif (seg >= 0): perubahan sudut roda tersebar sepanjang satu primitif (s_p/u_ref);
        # bagian spline (seg = -1): per sampel
        prim = primitive_pairs(seg, n)
        if joint is not None:
            prim = prim | joint[1:]
        rate = np.where(prim, step / P.s_p, step / ds) * vp.u_ref
        ddot[1:] = np.where(stop[1:], 0.0, rate)
    omega = wheel_speeds(ub, vb, r, delta, ddot, vp.steer_axes, vp.e, vp.wheel_radius)
    return Path(np.asarray(s, float), np.asarray(x, float), np.asarray(y, float), np.asarray(theta, float),
                np.asarray(kappa, float), np.asarray(mu, int), np.asarray(sigma, int), stop, delta, omega,
                source, map_version, seg, joint)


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


def rebuild(parts, P, map_version=0, source="mixed"):
    """Gabung beberapa Path (mis. Gamma_lama + segmen + Gamma_lama) lalu ulangi langkah 3-5.
    Titik pertama bagian berikutnya dibuang bila berimpit. seg bagian primitif diberi offset
    agar tetap unik; bagian spline seg = -1. Tanda henti asli tiap bagian dipertahankan."""
    xs, ys, ts, ks, ms, sg, sp, st, jt = [], [], [], [], [], [], [], [], []
    off = 0
    for j, p in enumerate(parts):
        a = 0
        if xs and len(p) and np.hypot(p.x[0] - xs[-1][-1], p.y[0] - ys[-1][-1]) < 1e-9:
            a = 1
        seg = np.full(len(p), -1) if p.seg is None else np.where(p.seg >= 0, p.seg + off, -1)
        if p.seg is not None and (p.seg >= 0).any():
            off += int(p.seg.max()) + 1
        stop = p.stop.copy()
        if j < len(parts) - 1:
            stop[-1] = False                       # ujung bagian bukan tujuan
        joint = np.zeros(len(p), dtype=bool) if p.joint is None else p.joint.copy()
        if j > 0 and len(p) > a:
            joint[a] = True                         # pasangan (ujung bagian lalu, awal bagian ini)
        for lst, v in ((xs, p.x), (ys, p.y), (ts, p.theta), (ks, p.kappa), (ms, p.mu), (sg, seg),
                       (sp, p.sigma), (st, stop), (jt, joint)):
            lst.append(v[a:])
    c = [np.concatenate(v) for v in (xs, ys, ts, ks, ms, sg, sp, st, jt)]
    x, y, th, k, mu, seg, sigma, stop, joint = c
    s = np.r_[0.0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    return finalize(s, x, y, th, k, mu, sigma, P, source, map_version, seg, force_stop=stop, joint=joint)
