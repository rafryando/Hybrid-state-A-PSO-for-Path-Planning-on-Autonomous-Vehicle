"""Footprint: tiga lingkaran (pencarian/PSO) dan poligon bodi + roda (validator)."""
from __future__ import annotations

import numpy as np
import shapely
from shapely.geometry import Polygon

from hapso.geometry import to_world


def circle_centers(x, y, theta, circle_x):
    """Pusat lingkaran di kerangka peta. x, y, theta array [...]; hasil [..., n_lingkaran, 2]."""
    cx = np.asarray(circle_x, dtype=float)
    x, y, theta = (np.asarray(a, dtype=float)[..., None] for a in (x, y, theta))
    return np.stack([x + cx * np.cos(theta), y + cx * np.sin(theta)], axis=-1)


def _rect(cx, cy, half_l, half_w, ang):
    c, s = np.cos(ang), np.sin(ang)
    pts = [(half_l, half_w), (-half_l, half_w), (-half_l, -half_w), (half_l, -half_w)]
    return [(cx + c * a - s * b, cy + s * a + c * b) for a, b in pts]


def body_local(vp):
    """Sudut bodi di kerangka kendaraan."""
    f, b, w = vp.body_front_x, vp.body_rear_x, vp.body_width / 2
    return np.array([(f, w), (b, w), (b, -w), (f, -w)])


def wheel_local(vp, deltas):
    """Empat persegi panjang roda di kerangka kendaraan untuk sudut roda deltas (FL, FR, RL, RR)."""
    rects = []
    for (ax, ay), d in zip(vp.steer_axes, deltas):
        side = 1.0 if ay > 0 else -1.0
        cx = ax - side * vp.e * np.sin(d)
        cy = ay + side * vp.e * np.cos(d)
        rects.append(np.array(_rect(cx, cy, vp.wheel_diameter / 2, vp.wheel_width / 2, d)))
    return rects


def footprint_polygons(x, y, theta, deltas, vp):
    """Poligon Shapely bodi + empat roda di kerangka peta."""
    shapes = [body_local(vp)] + wheel_local(vp, deltas)
    out = []
    for pts in shapes:
        wx, wy = to_world(pts[:, 0], pts[:, 1], x, y, theta)
        out.append(Polygon(np.column_stack([wx, wy])))
    return out


def required_radius(vp, circle_x, deltas, corners_only=True, step=0.002):
    """Jari-jari minimum agar lingkaran di circle_x menutupi bodi + roda.

    corners_only=True: jarak sudut-sudut bentuk ke pusat terdekat (cara naskah: 0.844 / 0.885 /
    0.92 m). False: sampel rapat sepanjang tepi (penutupan sebenarnya, sedikit lebih besar)."""
    shapes = [body_local(vp)] + wheel_local(vp, deltas)
    if corners_only:
        pts = np.vstack(shapes)
    else:
        pts = []
        for p in shapes:
            ring = Polygon(p).exterior
            n = max(int(ring.length / step), 4)
            pts.append(shapely.get_coordinates(ring.interpolate(np.linspace(0, ring.length, n))))
        pts = np.vstack(pts)
    centers = np.column_stack([np.asarray(circle_x), np.zeros(len(circle_x))])
    d = np.linalg.norm(pts[:, None, :] - centers[None], axis=-1).min(axis=1)
    return float(d.max())
