"""Dynamic Window Approach (Fox, Burgard & Thrun 1997), implementasi sendiri untuk kendaraan mode busur.

Ruang cari (v, omega) ditulis sebagai (v, kappa) dengan omega = v kappa. Jendela dinamis: |dv| <= a dt, |kappa| <= kappa_max, dan perubahan
sudut roda <= delta_dot_max * v dt / u_ref, yaitu batas laju kemudi pada u_ref yang juga dipakai validator untuk semua metode.
Kecepatan layak: kendaraan masih bisa berhenti sebelum tabrakan di sepanjang busurnya. Skor Fox: heading, dist, velocity.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from hapso.search.hybrid_astar import clearance
from hapso.vehicle.kinematics import steering_from_kappa


@dataclass(frozen=True)
class DWAParams:
    dt: float = 0.1               # siklus kendali (s)
    n_v: int = 5
    n_k: int = 21
    horizon: float = 3.0          # panjang busur yang diperiksa (m)
    lookahead: float = 3.0        # jarak titik pandu di jalur Field D* (m)
    w_heading: float = 2.0        # bobot Fox dkk.: 2.0, 0.2, 0.2
    w_dist: float = 0.2
    w_vel: float = 0.2


def arcs(pose, kappa, s, sigma=1):
    """Pose sepanjang busur: kappa [...], s [n] -> x, y, theta [..., n]."""
    x, y, th = pose
    k = np.asarray(kappa, float)[..., None]
    d = sigma * np.asarray(s, float)
    a = k * d
    small = np.abs(k) < 1e-9
    kk = np.where(small, 1.0, k)
    dx = np.where(small, d * math.cos(th), (np.sin(th + a) - math.sin(th)) / kk)
    dy = np.where(small, d * math.sin(th), (math.cos(th) - np.cos(th + a)) / kk)
    return x + dx, y + dy, th + a


class DWA:
    def __init__(self, P, gm, q=DWAParams()):
        self.P, self.gm, self.q = P, gm, q
        self.K = np.linspace(-P.kappa_max, P.kappa_max, 401)
        self.D = steering_from_kappa(self.K, P.vehicle.steer_axes)
        # rapat (r_m/16) pada bagian yang ditempuh satu siklus, Delta s pada sisanya
        fine, near = P.env.r_m / 16, 2 * P.vehicle.u_ref * q.dt
        self.s = np.r_[np.arange(1, round(near / fine) + 1) * fine, np.arange(near + P.ds, q.horizon + 1e-9, P.ds)]
        self.w = np.linspace(0.0, 1.0, q.n_k)

    def window(self, v, kappa):
        """Kandidat (v, kappa) [n_v, n_k] yang tercapai dalam satu siklus."""
        vp, q = self.P.vehicle, self.q
        vs = np.linspace(max(0.0, v - vp.a_dec * q.dt), min(vp.u_ref, v + vp.a_dec * q.dt), q.n_v)
        dd = np.abs(self.D - steering_from_kappa(kappa, vp.steer_axes)).max(axis=1)
        lim = vp.delta_dot_max * vs * q.dt / vp.u_ref
        i0 = int(np.argmin(np.abs(self.K - kappa)))
        # batas kappa: interpolasi dd (monoton menjauhi kappa) di kedua sisi
        hi = np.interp(lim, np.r_[0.0, np.maximum.accumulate(dd[i0 + 1:])], np.r_[kappa, self.K[i0 + 1:]])
        lo = np.interp(lim, np.r_[0.0, np.maximum.accumulate(dd[:i0][::-1])], np.r_[kappa, self.K[:i0][::-1]])
        k = lo[:, None] + (hi - lo)[:, None] * self.w
        return np.broadcast_to(vs[:, None], k.shape), k

    def free_length(self, pose, kappa, sigma=1):
        """Panjang busur bebas tabrakan (d_k >= d_margin) dari pose, paling jauh horizon."""
        e = self.P.env
        x, y, th = arcs(pose, kappa, self.s, sigma)
        ok = clearance(self.gm, x, y, th, e.circle_x, e.rho) >= e.d_margin
        n = np.where(ok.all(axis=-1), len(self.s), np.argmin(ok, axis=-1))
        return np.where(n > 0, self.s[np.maximum(n - 1, 0)], 0.0)

    def heading(self, pose, kappa, s, target, sigma=1, rear=False):
        """Suku heading Fox: 1 - |sudut ke titik pandu| / pi pada pose setelah s meter (rear: sudut dari arah belakang kendaraan)."""
        k, s = np.broadcast_arrays(np.asarray(kappa, float), np.asarray(s, float))
        x0, y0, th0 = pose
        d = sigma * s
        a = k * d
        small = np.abs(k) < 1e-9
        kk = np.where(small, 1.0, k)
        x = x0 + np.where(small, d * math.cos(th0), (np.sin(th0 + a) - math.sin(th0)) / kk)
        y = y0 + np.where(small, d * math.sin(th0), (math.cos(th0) - np.cos(th0 + a)) / kk)
        e = np.arctan2(target[1] - y, target[0] - x) - (th0 + a) + (math.pi if rear else 0.0)
        return 1.0 - np.abs((e + math.pi) % (2 * math.pi) - math.pi) / math.pi

    def step(self, pose, v, kappa, target, sigma=1):
        """(v', kappa') terbaik searah sigma (v = besar kecepatan), atau None bila tidak ada kecepatan yang layak."""
        q, vp = self.q, self.P.vehicle
        V, K = self.window(v, kappa)
        free = self.free_length(pose, K, sigma)
        stop = V * q.dt + V ** 2 / (2 * vp.a_dec)                       # posisi setelah perlambatan maksimum
        ok = (stop <= free + 1e-9) & (V > 1e-6)
        if not ok.any():
            return None
        score = (q.w_heading * self.heading(pose, K, stop, target, sigma, sigma < 0) + q.w_dist * free / self.s[-1] + q.w_vel * V / vp.u_ref)
        i = int(np.argmax(np.where(ok, score, -np.inf)))
        return float(V.flat[i]), float(K.flat[i])
