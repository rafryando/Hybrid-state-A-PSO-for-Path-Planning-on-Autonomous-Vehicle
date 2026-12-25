"""Primitif gerak: busur maju (F) / mundur (R) dengan kappa' tetap sepanjang s_p; crab-left (C)
hanya bila mode eksploratif diaktifkan."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from hapso.vehicle.kinematics import integrate_arc, steering_from_kappa

MODES = {"F": (1, 0.0), "R": (-1, 0.0), "C": (1, None)}  # sigma, beta (None = crab_beta)


@dataclass(frozen=True)
class Primitive:
    mode: str
    ikappa: int
    kappa: float
    sigma: int
    beta: float
    local: np.ndarray      # [n, 3] pose sampel (x, y, theta) relatif awal, termasuk ujung
    length: float


class PrimitiveSet:
    def __init__(self, P, modes=None, steer_step_max=None):
        vp = P.vehicle
        self.modes = tuple(modes or P.search.modes)
        km = P.kappa_max
        self.K = np.array([-km, -km / 2, 0.0, km / 2, km])
        self.izero = 2
        self.s_p = P.s_p
        # sudut roda per kappa (mode busur) dan tabel transisi |delta_i(k') - delta_i(k)| <= batas
        self.deltas = steering_from_kappa(self.K, vp.steer_axes)          # [5, 4]
        jump = np.abs(self.deltas[:, None, :] - self.deltas[None, :, :]).max(axis=2)
        in_limit = np.abs(self.deltas).max(axis=1) <= vp.delta_max
        # steer_step_max (rad): pengganti batas naskah, hanya untuk eksperimen ablasi
        lim = P.steer_step_max if steer_step_max is None else steer_step_max
        self.allowed = (jump <= lim + 1e-9) & in_limit[None, :]
        n = max(1, math.ceil(self.s_p / (P.env.r_m / 2) - 1e-9))         # interval <= r_m/2
        s = np.linspace(self.s_p / n, self.s_p, n)
        self.prims = []
        for mode in self.modes:
            sigma, beta = MODES[mode]
            if mode == "C":
                beta = vp.crab_beta
                ks = [self.izero]
            else:
                ks = range(len(self.K))
            for ik in ks:
                kap = float(self.K[ik]) if mode != "C" else 0.0
                x, y, th = integrate_arc(0.0, 0.0, 0.0, kap, s, sigma, beta)
                self.prims.append(Primitive(mode, ik, kap, sigma, beta, np.column_stack([x, y, th]), self.s_p))
        self.all_arc = all(MODES[m][1] == 0.0 for m in self.modes)  # semua mode v = 0 -> h_RS dipakai

    def successors(self, mode, ikappa):
        """Primitif yang lolos uji (2) mode in P dan (3) laju kemudi dari keadaan (mode, ikappa)."""
        out = []
        for p in self.prims:
            if p.mode != mode:
                out.append(p)                      # ganti mode = titik henti, tanpa uji laju kemudi
            elif mode == "C" or self.allowed[ikappa, p.ikappa]:
                out.append(p)
        return out
