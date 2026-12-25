"""Metrik Tabel 3.10 untuk satu jalur global dan satu kejadian perencanaan ulang."""
from __future__ import annotations

import math

import numpy as np

from hapso.env.grid_map import FREE
from hapso.optim.objective import path_components
from hapso.path.validator import polygon_clearance, validate
from hapso.search.hybrid_astar import clearance

KINEMATIC = ("kappa", "yaw_rate", "wheel_speed", "steer_angle", "steer_rate")


def path_metrics(path, P, gm, norm=None):
    c = path_components(path, P, gm)
    d = clearance(gm, path.x, path.y, path.theta, P.env.circle_x, P.env.rho)
    return {"panjang": float(c.length), "d_min": float(d.min()), "d_rata": float(d.mean()),
            "J_smooth": float(c.smooth), "J_steer": float(c.steer), "kappa_maks": float(np.abs(path.kappa).max()),
            "ganti_mode": int((np.diff(path.sigma) != 0).sum()), "henti": int(path.stop[:-1].sum()),
            "J": float(norm.J(c)) if norm is not None else math.nan,
            "J_clear": float(c.clear / (c.n * P.env.d_safe ** 2))}


def violations(path, P, gm):
    """(jumlah pelanggaran kinematika, clearance poligon minimum, jenis pelanggaran)."""
    v = validate(path, P, gm)
    return sum(x[1] in KINEMATIC for x in v.violations), float(v.d_min_poly), "+".join(v.kinds())


def audit_clearance(path, P, gm, step=1):
    """Clearance poligon minimum di semua sampel, tanpa prafilter lingkaran (audit terpisah dari validator)."""
    vp = P.vehicle
    reach = abs(vp.body_rear_x) + vp.e + vp.wheel_diameter + P.env.d_margin + gm.resolution
    return float(min(polygon_clearance(gm, path.x[k], path.y[k], path.theta[k], path.delta[k], vp, reach)
                     for k in range(0, len(path), step)))


def lateral_deviation(new, old):
    """Jarak terbesar titik jalur baru ke polyline jalur lama (m)."""
    from scipy.spatial import cKDTree
    d, _ = cKDTree(np.column_stack([old.x, old.y])).query(np.column_stack([new.x, new.y]))
    return float(d.max())


__all__ = ["FREE", "path_metrics", "violations", "audit_clearance", "lateral_deviation"]
