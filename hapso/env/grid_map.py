"""GridMap: occupancy int8 (0 bebas, 1 terisi, -1 tak diketahui), EDT, versi peta, update O_new."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.ndimage import distance_transform_edt

FREE, OCCUPIED, UNKNOWN = 0, 1, -1


@dataclass
class GridMap:
    grid: np.ndarray            # [baris = y, kolom = x], int8
    resolution: float
    origin: tuple               # (x, y) pojok kiri-bawah sel (0, 0)
    version: int = 0
    _edt: np.ndarray | None = field(default=None, repr=False)

    @property
    def shape(self):
        return self.grid.shape

    def world_to_grid(self, x, y):
        """(kolom, baris) bertipe int, tervektorisasi."""
        c = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(np.int64)
        r = np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(np.int64)
        return c, r

    def grid_to_world(self, col, row):
        """Pusat sel."""
        return (self.origin[0] + (np.asarray(col) + 0.5) * self.resolution,
                self.origin[1] + (np.asarray(row) + 0.5) * self.resolution)

    def in_bounds(self, col, row):
        h, w = self.grid.shape
        return (col >= 0) & (col < w) & (row >= 0) & (row < h)

    # ------------------------------------------------------------------ EDT
    def _edt_of(self, free):
        """Jarak (m) pusat sel bebas ke TEPI sel tidak-bebas terdekat (pusat-ke-pusat - r_m/2)."""
        d = distance_transform_edt(free) * self.resolution - self.resolution / 2
        return np.maximum(d, 0.0).astype(np.float32)

    def edt(self) -> np.ndarray:
        """EDT (m) ke tepi sel tidak-bebas terdekat; tak diketahui = terisi; sel terisi = 0."""
        if self._edt is None:
            self._edt = self._edt_of(self.grid == FREE)
        return self._edt

    def distance_at(self, x, y):
        """EDT pada titik dunia (sel terdekat); di luar peta = 0."""
        c, r = self.world_to_grid(x, y)
        ok = self.in_bounds(c, r)
        out = np.zeros(np.shape(c), dtype=np.float32)
        out[ok] = self.edt()[r[ok], c[ok]]
        return out

    def inflated_free(self, radius: float) -> np.ndarray:
        """Sel bebas yang berjarak >= radius dari rintangan."""
        return self.edt() >= radius

    # ------------------------------------------------------------- update O_new
    def add_obstacles(self, obstacles, margin: float) -> tuple:
        """M_{k+1} = M_k U O_new. obstacles: daftar (x, y, radius) atau poligon Shapely di
        kerangka peta. EDT dihitung ulang hanya pada jendela bbox + margin (>= d_safe + rho).
        Mengembalikan bbox sel terdampak (r0, r1, c0, c1), eksklusif di ujung."""
        from shapely import contains_xy
        from shapely.geometry.base import BaseGeometry

        h, w = self.grid.shape
        boxes = []
        res = self.resolution
        for ob in obstacles:
            if isinstance(ob, BaseGeometry):
                x0, y0, x1, y1 = ob.bounds
            else:
                x, y, rad = ob
                x0, y0, x1, y1 = x - rad, y - rad, x + rad, y + rad
            c0, r0 = self.world_to_grid(x0 - res, y0 - res)
            c1, r1 = self.world_to_grid(x1 + res, y1 + res)
            c0, r0 = max(int(c0), 0), max(int(r0), 0)
            c1, r1 = min(int(c1) + 1, w), min(int(r1) + 1, h)
            if c0 >= c1 or r0 >= r1:
                continue
            cc, rr = np.meshgrid(np.arange(c0, c1), np.arange(r0, r1))
            px, py = self.grid_to_world(cc, rr)
            if isinstance(ob, BaseGeometry):
                # sel ditandai bila pusatnya dalam poligon yang dibesarkan setengah sel
                mask = contains_xy(ob.buffer(res / 2), px, py)
            else:
                mask = np.hypot(px - x, py - y) <= rad + res / 2
            self.grid[r0:r1, c0:c1][mask] = OCCUPIED
            boxes.append((r0, r1, c0, c1))
        self.version += 1
        if not boxes:
            return None
        r0 = min(b[0] for b in boxes); r1 = max(b[1] for b in boxes)
        c0 = min(b[2] for b in boxes); c1 = max(b[3] for b in boxes)
        if self._edt is not None:
            self._update_edt_local((r0, r1, c0, c1), margin)
        return (r0, r1, c0, c1)

    def _update_edt_local(self, bbox, margin):
        """Pada jendela bbox + margin: EDT_baru = min(EDT_lama, EDT_jendela). Tepat di dalam
        jendela karena rintangan hanya bertambah (lihat ASSUMPTIONS)."""
        m = int(np.ceil(margin / self.resolution))
        h, w = self.grid.shape
        r0, r1, c0, c1 = bbox
        R0, R1, C0, C1 = max(r0 - m, 0), min(r1 + m, h), max(c0 - m, 0), min(c1 + m, w)
        win = self.grid[R0:R1, C0:C1] == FREE
        local = self._edt_of(win)
        self._edt[R0:R1, C0:C1] = np.minimum(self._edt[R0:R1, C0:C1], local)

    def crop(self, r0, r1, c0, c1) -> "GridMap":
        sub = GridMap(self.grid[r0:r1, c0:c1].copy(), self.resolution,
                      (self.origin[0] + c0 * self.resolution, self.origin[1] + r0 * self.resolution),
                      self.version)
        return sub

    def copy(self) -> "GridMap":
        g = GridMap(self.grid.copy(), self.resolution, self.origin, self.version)
        g._edt = None if self._edt is None else self._edt.copy()
        return g
