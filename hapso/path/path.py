"""Struktur jalur Gamma (Subbab 3.2.2.5) dan ekspor sesuai isi Path4WIS.msg."""
from __future__ import annotations

import csv
import json
from dataclasses import dataclass, field

import numpy as np

MODE_CODE = {"F": 0, "R": 1, "C": 2}
MODE_NAME = {v: k for k, v in MODE_CODE.items()}


@dataclass
class Path:
    s: np.ndarray
    x: np.ndarray
    y: np.ndarray
    theta: np.ndarray
    kappa: np.ndarray
    mu: np.ndarray          # kode mode (0 F, 1 R, 2 C)
    sigma: np.ndarray       # +1 maju, -1 mundur
    stop: np.ndarray        # tanda henti
    delta: np.ndarray       # [N, 4] sudut roda FL, FR, RL, RR (rad)
    omega: np.ndarray       # [N, 4] kecepatan sudut roda pada u_ref (rad/s)
    source: str             # 'primitive' atau 'spline'
    map_version: int = 0
    seg: np.ndarray | None = None   # indeks primitif tiap sampel (jalur primitif); -1 = spline
    joint: np.ndarray | None = None  # True di sampel pertama bagian sambungan (aturan per primitif)
    meta: dict = field(default_factory=dict)

    def __len__(self):
        return len(self.s)

    @property
    def length(self) -> float:
        return float(np.hypot(np.diff(self.x), np.diff(self.y)).sum())

    def slice(self, i0, i1) -> "Path":
        """Sampel [i0, i1) dengan s dimulai dari nilai aslinya."""
        sl = slice(i0, i1)
        return Path(self.s[sl], self.x[sl], self.y[sl], self.theta[sl], self.kappa[sl], self.mu[sl],
                    self.sigma[sl], self.stop[sl], self.delta[sl], self.omega[sl], self.source,
                    self.map_version, None if self.seg is None else self.seg[sl],
                    None if self.joint is None else self.joint[sl], dict(self.meta))

    def rows(self):
        for k in range(len(self)):
            yield {"s": float(self.s[k]), "x": float(self.x[k]), "y": float(self.y[k]),
                   "theta": float(self.theta[k]), "kappa": float(self.kappa[k]),
                   "mu": MODE_NAME[int(self.mu[k])], "sigma": int(self.sigma[k]), "stop": bool(self.stop[k])}

    def to_json(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"map_version": self.map_version, "source": self.source, "points": list(self.rows())}, f)

    def to_csv(self, path):
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=["s", "x", "y", "theta", "kappa", "mu", "sigma", "stop"])
            w.writeheader()
            w.writerows(self.rows())


def concat(paths, source=None) -> Path:
    """Gabung jalur; s dihitung ulang kumulatif. Titik pertama jalur berikutnya dibuang bila
    berimpit dengan titik terakhir sebelumnya."""
    parts = [paths[0]]
    for p in paths[1:]:
        prev = parts[-1]
        same = len(p) and np.hypot(p.x[0] - prev.x[-1], p.y[0] - prev.y[-1]) < 1e-9
        parts.append(p.slice(1, len(p)) if same else p)
    cat = {k: np.concatenate([getattr(p, k) for p in parts]) for k in
           ("x", "y", "theta", "kappa", "mu", "sigma", "stop", "delta", "omega")}
    s = np.r_[0.0, np.cumsum(np.hypot(np.diff(cat["x"]), np.diff(cat["y"])))]
    return Path(s=s, source=source or parts[0].source, map_version=max(p.map_version for p in parts), **cat)
