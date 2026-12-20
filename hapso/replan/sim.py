"""Simulator sederhana: kendaraan mengikuti jalur aktif pada u_max tanpa dinamika (untuk k_c / k_a),
menyuntikkan O_new pada d_hit tertentu, dengan latensi t_lat dan pengereman a_dec saat HOLD."""
from __future__ import annotations

import math

import numpy as np

from hapso.replan.local import HOLD, nearest_index


class FakeClock:
    """Jam yang maju hanya bila diminta (uji deterministik)."""

    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


class VehicleSim:
    def __init__(self, P, path, speed=None):
        self.P = P
        self.path = path
        self.speed = P.vehicle.u_max if speed is None else speed
        self.s = 0.0
        self.stopped = False
        self.braking_left = None       # sisa jarak pengereman (m)

    def pose(self):
        p = self.path
        x = float(np.interp(self.s, p.s, p.x))
        y = float(np.interp(self.s, p.s, p.y))
        th = float(np.interp(self.s, p.s, np.unwrap(p.theta)))
        return x, y, math.remainder(th, 2 * math.pi)

    def index(self):
        return int(np.searchsorted(self.path.s, self.s))

    def advance(self, dt):
        if self.stopped:
            return
        step = self.speed * dt
        if self.braking_left is not None:
            # perlambatan a_dec sampai berhenti
            v = self.speed
            a = self.P.vehicle.a_dec
            v_new = max(v - a * dt, 0.0)
            step = min((v + v_new) / 2 * dt, self.braking_left)
            self.braking_left -= step
            self.speed = v_new
            if v_new == 0.0 or self.braking_left <= 1e-9:
                self.stopped = True
        self.s = min(self.s + step, self.path.s[-1])
        if self.s >= self.path.s[-1] - 1e-9:
            self.stopped = True

    def hold(self):
        """Mulai mengerem setelah latensi: jarak henti = u t_lat + u^2 / (2 a_dec)."""
        if self.braking_left is None and not self.stopped:
            v = self.speed
            self.s = min(self.s + v * self.P.replan.t_lat, self.path.s[-1])
            self.braking_left = v * v / (2 * self.P.vehicle.a_dec)

    def resume(self, path):
        x, y, _ = self.pose()
        self.path = path
        self.s = float(path.s[nearest_index(path, x, y)])
        self.speed = self.P.vehicle.u_max
        self.stopped = False
        self.braking_left = None

    def pose_fn(self, clock, t_detect):
        """Pose terbaru selama perencanaan ulang: kendaraan terus bergerak sejak kejadian O_new.
        (t_lat dan t_pose sudah diperhitungkan di rumus k_a pada R3.)"""
        s0 = self.s

        def f():
            if self.stopped:
                return self.pose()
            ds = self.speed * (clock() - t_detect)
            x = float(np.interp(min(s0 + ds, self.path.s[-1]), self.path.s, self.path.x))
            y = float(np.interp(min(s0 + ds, self.path.s[-1]), self.path.s, self.path.y))
            th = float(np.interp(min(s0 + ds, self.path.s[-1]), self.path.s, np.unwrap(self.path.theta)))
            return x, y, th
        return f


def place_for_dhit(P, gm, path, obstacle_s, lateral, radius, d_hit):
    """Rintangan lingkaran di jalur (s, offset lateral) dan posisi kendaraan s_c sehingga jarak
    sepanjang jalur dari kendaraan ke k_hit = d_hit. Mengembalikan (obstacle, s_c, s_hit)."""
    from hapso.search.hybrid_astar import clearance

    k = int(np.searchsorted(path.s, obstacle_s))
    th = path.theta[k]
    ox = path.x[k] - lateral * math.sin(th)
    oy = path.y[k] + lateral * math.cos(th)
    test = gm.copy()
    test.add_obstacles([(ox, oy, radius)], margin=P.env.d_safe + P.env.rho)
    d = clearance(test, path.x, path.y, path.theta, P.env.circle_x, P.env.rho)
    bad = np.flatnonzero(d < P.env.d_margin)
    if len(bad) == 0:
        return (ox, oy, radius), None, None
    s_hit = float(path.s[bad[0]])
    return (ox, oy, radius), max(s_hit - d_hit, 0.0), s_hit
