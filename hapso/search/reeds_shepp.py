"""Kurva Reeds-Shepp (radius R_min): panjang terpendek dan segmennya.

Rumus mengikuti Reeds & Shepp (1990) dalam bentuk yang dipakai OMPL (ReedsSheppStateSpace):
keluarga CSC, CCC, CCCC, CCSC, CCSCC dengan transformasi timeflip, reflect, dan backwards.
Koordinat dinormalisasi dengan R; panjang segmen bertanda (+ maju, - mundur).
"""
from __future__ import annotations

import math

PI = math.pi
TWO_PI = 2 * math.pi
ZERO = 10 * 2.220446049250313e-16
HALF_PI = 0.5 * math.pi

# jenis segmen per tipe jalur (N = kosong), sama dengan tabel OMPL
TYPES = [
    "LRLNN", "RLRNN", "LRLRN", "RLRLN", "LRSLN", "RLSRN", "LSRLN", "RSLRN", "LRSRN",
    "RLSLN", "RSRLN", "LSLRN", "LSRNN", "RSLNN", "LSLNN", "RSRNN", "LRSLR", "RLSRL",
]


def _mod2pi(x):
    v = math.fmod(x, TWO_PI)
    if v < -PI:
        v += TWO_PI
    elif v > PI:
        v -= TWO_PI
    return v


def _polar(x, y):
    return math.hypot(x, y), math.atan2(y, x)


def _tau_omega(u, v, xi, eta, phi):
    delta = _mod2pi(u - v)
    A = math.sin(u) - math.sin(delta)
    B = math.cos(u) - math.cos(delta) - 1.0
    t1 = math.atan2(eta * A - xi * B, xi * A + eta * B)
    t2 = 2.0 * (math.cos(delta) - math.cos(v) - math.cos(u)) + 3.0
    tau = _mod2pi(t1 + PI) if t2 < 0 else _mod2pi(t1)
    return tau, _mod2pi(tau - u + v - phi)


# ---------------------------------------------------------------- rumus dasar
def _LpSpLp(x, y, phi):
    u, t = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if t >= -ZERO:
        v = _mod2pi(phi - t)
        if v >= -ZERO:
            return t, u, v
    return None


def _LpSpRp(x, y, phi):
    u1, t1 = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    u1 = u1 * u1
    if u1 >= 4.0:
        u = math.sqrt(u1 - 4.0)
        theta = math.atan2(2.0, u)
        t = _mod2pi(t1 + theta)
        v = _mod2pi(t - phi)
        if t >= -ZERO and v >= -ZERO:
            return t, u, v
    return None


def _LpRmL(x, y, phi):
    xi, eta = x - math.sin(phi), y - 1.0 + math.cos(phi)
    u1, theta = _polar(xi, eta)
    if u1 <= 4.0:
        u = -2.0 * math.asin(0.25 * u1)
        t = _mod2pi(theta + 0.5 * u + PI)
        v = _mod2pi(phi - t + u)
        if t >= -ZERO and u <= ZERO:
            return t, u, v
    return None


def _LpRupLumRm(x, y, phi):
    xi, eta = x + math.sin(phi), y - 1.0 - math.cos(phi)
    rho = 0.25 * (2.0 + math.hypot(xi, eta))
    if rho <= 1.0:
        u = math.acos(rho)
        t, v = _tau_omega(u, -u, xi, eta, phi)
        if t >= -ZERO and v <= ZERO:
            return t, u, v
    return None


def _LpRumLumRp(x, y, phi):
    xi, eta = x + math.sin(phi), y - 1.0 - math.cos(phi)
    rho = (20.0 - xi * xi - eta * eta) / 16.0
    if 0.0 <= rho <= 1.0:
        u = -math.acos(rho)
        if u >= -HALF_PI:
            t, v = _tau_omega(u, u, xi, eta, phi)
            if t >= -ZERO and v >= -ZERO:
                return t, u, v
    return None


def _LpRmSmLm(x, y, phi):
    xi, eta = x - math.sin(phi), y - 1.0 + math.cos(phi)
    rho, theta = _polar(xi, eta)
    if rho >= 2.0:
        r = math.sqrt(rho * rho - 4.0)
        u = 2.0 - r
        t = _mod2pi(theta + math.atan2(r, -2.0))
        v = _mod2pi(phi - HALF_PI - t)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return t, u, v
    return None


def _LpRmSmRm(x, y, phi):
    xi, eta = x + math.sin(phi), y - 1.0 - math.cos(phi)
    rho, theta = _polar(-eta, xi)
    if rho >= 2.0:
        t = theta
        u = 2.0 - rho
        v = _mod2pi(t + HALF_PI - phi)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return t, u, v
    return None


def _LpRmSLmRp(x, y, phi):
    xi, eta = x + math.sin(phi), y - 1.0 - math.cos(phi)
    rho, _ = _polar(xi, eta)
    if rho >= 2.0:
        u = 4.0 - math.sqrt(rho * rho - 4.0)
        if u <= ZERO:
            t = _mod2pi(math.atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta))
            v = _mod2pi(t - phi)
            if t >= -ZERO and v >= -ZERO:
                return t, u, v
    return None


# -------------------------------------------------------- keluarga + transformasi
def _candidates(x, y, phi):
    """Semua kandidat (tipe, [panjang segmen bertanda]) dalam koordinat ternormalisasi."""
    out = []
    flips = ((x, y, phi, 1, 0), (-x, y, -phi, -1, 0), (x, -y, -phi, 1, 1), (-x, -y, phi, -1, 1))

    def add(fn, base, make):
        for xx, yy, pp, sgn, refl in flips:
            r = fn(xx, yy, pp)
            if r is not None:
                out.append((base + refl, [sgn * s for s in make(*r)]))

    add(_LpSpLp, 14, lambda t, u, v: (t, u, v))
    add(_LpSpRp, 12, lambda t, u, v: (t, u, v))
    add(_LpRmL, 0, lambda t, u, v: (t, u, v))
    add(_LpRupLumRm, 2, lambda t, u, v: (t, u, -u, v))
    add(_LpRumLumRp, 2, lambda t, u, v: (t, u, u, v))
    add(_LpRmSmLm, 4, lambda t, u, v: (t, -HALF_PI, u, v))
    add(_LpRmSmRm, 8, lambda t, u, v: (t, -HALF_PI, u, v))
    add(_LpRmSLmRp, 16, lambda t, u, v: (t, -HALF_PI, u, -HALF_PI, v))

    # backwards: urutan segmen dibalik
    xb = x * math.cos(phi) + y * math.sin(phi)
    yb = x * math.sin(phi) - y * math.cos(phi)
    flips = ((xb, yb, phi, 1, 0), (-xb, yb, -phi, -1, 0), (xb, -yb, -phi, 1, 1), (-xb, -yb, phi, -1, 1))
    add(_LpRmL, 0, lambda t, u, v: (v, u, t))
    add(_LpRmSmLm, 6, lambda t, u, v: (v, u, -HALF_PI, t))
    add(_LpRmSmRm, 10, lambda t, u, v: (v, u, -HALF_PI, t))
    return out


def _normalize(start, goal, R):
    x0, y0, t0 = start
    dx, dy = goal[0] - x0, goal[1] - y0
    c, s = math.cos(t0), math.sin(t0)
    return (c * dx + s * dy) / R, (-s * dx + c * dy) / R, _mod2pi(goal[2] - t0)


def shortest(start, goal, R, allow_reverse=True):
    """Jalur terpendek: (panjang [m], [(jenis 'L'|'R'|'S', panjang bertanda [m]), ...]) atau None."""
    best = None
    for typ, segs in _candidates(*_normalize(start, goal, R)):
        if not allow_reverse and any(s < -ZERO for s in segs):
            continue
        L = sum(abs(s) for s in segs)
        if best is None or L < best[0]:
            best = (L, typ, segs)
    if best is None:
        return None
    L, typ, segs = best
    words = [(TYPES[typ][i], segs[i] * R) for i in range(len(segs)) if abs(segs[i]) > ZERO]
    return L * R, words


_BASES = (_LpSpLp, _LpSpRp, _LpRmL, _LpRupLumRm, _LpRumLumRp, _LpRmSmLm, _LpRmSmRm, _LpRmSLmRp)
_EXTRA = (0, 0, 0, 1, 1, 1, 1, 2)   # panjang tetap di luar |t|+|u|+|v|: u ganda, pi/2, pi
_BACK = (_LpRmL, _LpRmSmLm, _LpRmSmRm)
_BACK_EXTRA = (0, 1, 1)


def _len_of(fn, extra, x, y, phi):
    r = fn(x, y, phi)
    if r is None:
        return math.inf
    t, u, v = r
    if extra == 0:
        return abs(t) + abs(u) + abs(v)
    if fn is _LpRupLumRm or fn is _LpRumLumRp:
        return abs(t) + 2 * abs(u) + abs(v)
    return abs(t) + abs(u) + abs(v) + (HALF_PI if extra == 1 else PI)


def length(start, goal, R):
    """Panjang Reeds-Shepp terpendek (m). Sama dengan shortest()[0], tanpa membentuk segmen."""
    x, y, phi = _normalize(start, goal, R)
    best = math.inf
    for xx, yy, pp in ((x, y, phi), (-x, y, -phi), (x, -y, -phi), (-x, -y, phi)):
        for fn, ex in zip(_BASES, _EXTRA):
            L = _len_of(fn, ex, xx, yy, pp)
            if L < best:
                best = L
    c, s = math.cos(phi), math.sin(phi)
    xb, yb = x * c + y * s, x * s - y * c
    for xx, yy, pp in ((xb, yb, phi), (-xb, yb, -phi), (xb, -yb, -phi), (-xb, -yb, phi)):
        for fn, ex in zip(_BACK, _BACK_EXTRA):
            L = _len_of(fn, ex, xx, yy, pp)
            if L < best:
                best = L
    return best * R


def segments(start, words, R):
    """Ubah kata RS menjadi segmen busur (x0, y0, theta0, kappa, sigma, panjang)."""
    from hapso.vehicle.kinematics import integrate_arc

    x, y, th = start
    out = []
    for kind, s in words:
        kappa = {"L": 1.0 / R, "R": -1.0 / R, "S": 0.0}[kind]
        sigma = 1 if s > 0 else -1
        out.append((x, y, th, kappa, sigma, abs(s)))
        x, y, th = (float(v) for v in integrate_arc(x, y, th, kappa, abs(s), sigma))
    return out, (x, y, th)
