"""Validator jalur (Subbab 3.2.2.5), dipakai SEMUA metode, pada versi peta terbaru.

Lima kendala pada u_ref: kappa <= kappa_max; u_ref|kappa| <= r_max; |omega_i| <= omega_max;
|delta_i| <= delta_max; laju kemudi (per sampel untuk spline, per primitif untuk jalur primitif;
lompatan bertanda henti bukan pelanggaran). Clearance poligon bodi + roda >= d_margin, dengan
prafilter lingkaran-EDT.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
import shapely

from hapso.env.grid_map import FREE
from hapso.search.hybrid_astar import clearance
from hapso.vehicle.footprint import footprint_polygons

TOL = 1e-6


@dataclass
class ValidationResult:
    ok: bool
    violations: list = field(default_factory=list)     # (indeks, jenis, nilai)
    d_min_poly: float = math.inf                         # clearance poligon minimum (yang dihitung)
    d_circle: np.ndarray | None = None                   # d_k lingkaran per sampel
    n_poly: int = 0                                      # jumlah sampel yang diperiksa poligon

    def kinds(self):
        return sorted({v[1] for v in self.violations})


def polygon_clearance(gm, x, y, theta, delta, vp, reach):
    """Jarak minimum poligon bodi + roda ke sel tidak-bebas (persegi r_m) di sekitar pose."""
    polys = footprint_polygons(x, y, theta, delta, vp)
    c0, r0 = gm.world_to_grid(x - reach, y - reach)
    c1, r1 = gm.world_to_grid(x + reach, y + reach)
    h, w = gm.shape
    if c0 < 0 or r0 < 0 or c1 >= w or r1 >= h:
        return -math.inf                                 # keluar peta = tak diketahui = terisi
    rr, cc = np.nonzero(gm.grid[r0:r1 + 1, c0:c1 + 1] != FREE)
    if len(rr) == 0:
        return math.inf
    res = gm.resolution
    bx, by = gm.origin[0] + (cc + c0) * res, gm.origin[1] + (rr + r0) * res
    boxes = shapely.box(bx, by, bx + res, by + res)
    body = shapely.union_all(polys)
    return float(shapely.distance(body, boxes).min())


def validate(path, P, gm, check_collision=True) -> ValidationResult:
    vp, env = P.vehicle, P.env
    V = []
    k_abs = np.abs(path.kappa)
    for i in np.flatnonzero(k_abs > P.kappa_max + TOL):
        V.append((int(i), "kappa", float(k_abs[i])))
    yaw = vp.u_ref * k_abs
    for i in np.flatnonzero(yaw > vp.r_max + TOL):
        V.append((int(i), "yaw_rate", float(yaw[i])))
    om = np.abs(path.omega).max(axis=1)
    for i in np.flatnonzero(om > vp.omega_max + TOL):
        V.append((int(i), "wheel_speed", float(om[i])))
    dl = np.abs(path.delta).max(axis=1)
    for i in np.flatnonzero(~np.isfinite(dl) | (dl > vp.delta_max + TOL)):
        V.append((int(i), "steer_angle", float(dl[i])))

    # laju kemudi: bagian primitif (seg >= 0) per primitif, bagian spline per sampel
    if len(path) > 1:
        dd = np.abs(np.diff(path.delta, axis=0)).max(axis=1)
        stopped = path.stop[1:]
        seg = path.seg if path.seg is not None else np.full(len(path), -1)
        prim = (seg[1:] >= 0) & (seg[:-1] >= 0)
        joint = np.zeros(len(path) - 1, bool) if path.joint is None else path.joint[1:]
        boundary = (prim & (np.diff(seg) != 0)) | joint     # sambungan: aturan per primitif
        prim = prim | joint
        inner = prim & ~boundary
        bad_prim = (boundary & (dd > P.steer_step_max + TOL)) | (inner & (dd > TOL))
        ds = np.maximum(np.diff(path.s), 1e-9)
        rate = vp.u_ref * dd / ds
        bad_spline = ~prim & (rate > vp.delta_dot_max + TOL)
        for i in np.flatnonzero(~stopped & bad_prim):
            V.append((int(i + 1), "steer_rate", math.degrees(float(dd[i]))))
        for i in np.flatnonzero(~stopped & bad_spline):
            V.append((int(i + 1), "steer_rate", math.degrees(float(rate[i]))))

    res = ValidationResult(ok=False)
    if check_collision:
        d = clearance(gm, path.x, path.y, path.theta, env.circle_x, env.rho)
        res.d_circle = d
        # lingkaran aman bila |delta| <= 15.1 deg dan d_k cukup jauh dari d_margin: galat baca sel
        # terdekat <= r_m/sqrt2, galat tepi sel diagonal ~0.04 m, selisih penutupan 3 mm (ASSUMPTIONS)
        safe_margin = gm.resolution / math.sqrt(2) + 0.05
        covered = np.abs(path.delta).max(axis=1) <= math.radians(15.1) + 1e-6
        need = ~covered | (d < env.d_margin + safe_margin)
        reach = abs(vp.body_rear_x) + vp.e + vp.wheel_diameter + env.d_margin + gm.resolution
        idx = np.flatnonzero(need)
        res.n_poly = len(idx)
        dmin = math.inf
        for i in idx:
            dp = polygon_clearance(gm, path.x[i], path.y[i], path.theta[i], path.delta[i], vp, reach)
            dmin = min(dmin, dp)
            if dp < env.d_margin:
                V.append((int(i), "clearance", dp))
        res.d_min_poly = dmin
    res.violations = V
    res.ok = not V
    return res
