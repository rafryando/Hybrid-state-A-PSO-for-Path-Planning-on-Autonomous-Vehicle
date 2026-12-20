"""
Obstakel dinamis untuk modul path planning.

Laporan vision (relatif mobil) diubah ke frame peta memakai pose mobil
saat deteksi, lalu dicap sebagai cakram pada occupancy grid. Grid bersih
disimpan supaya obstakel bisa dihapus tanpa memuat ulang peta.
"""

import math
from dataclasses import dataclass


def relative_to_map(pose, x_rel, y_rel):
    """
    Ubah titik relatif mobil (x depan, y kiri) ke frame peta.

    pose: objek dengan atribut x, y, heading (frame peta).
    """

    c = math.cos(pose.heading)
    s = math.sin(pose.heading)

    return (
        pose.x + c * x_rel - s * y_rel,
        pose.y + s * x_rel + c * y_rel,
    )


def stamp_disk(environment, cx, cy, radius):
    """
    Tandai sel occupancy grid yang pusatnya berada dalam cakram
    (cx, cy, radius) sebagai terisi (1). Return jumlah sel yang dicap.
    """

    res = environment.resolution
    c0, r0 = environment.world_to_grid(cx, cy)
    rad = int(math.ceil(radius / res)) + 1
    n = 0

    for dr in range(-rad, rad + 1):
        for dc in range(-rad, rad + 1):

            c, r = c0 + dc, r0 + dr

            if not (0 <= c < environment.width and 0 <= r < environment.height):
                continue

            x, y = environment.grid_to_world(c, r)

            if math.hypot(x - cx, y - cy) <= radius:
                environment.grid[r, c] = 1
                n += 1

    return n


@dataclass(frozen=True)
class MapObstacle:
    """Obstakel aktif di frame peta."""

    x: float
    y: float
    radius: float
    obstacle_id: str = None


class ObstacleMap:
    """
    Kelola obstakel dinamis di atas occupancy grid peta.

    margin: jarak aman tambahan (m) di sekeliling setiap obstakel yang
            ikut dicap ke grid. Default modul 1.0 m (sama dengan sistem
            kakak tingkat), sehingga rute selalu menjaga jarak itu.
    """

    def __init__(self, environment, margin=0.0):

        if not math.isfinite(margin) or margin < 0:
            raise ValueError("margin harus >= 0.")

        self.environment = environment
        self.margin = float(margin)
        self._clean_grid = environment.grid.copy()
        self._obstacles = []
        self.version = 0

    def add(self, report, pose):
        """Tambah ObstacleReport (relatif mobil) memakai pose saat deteksi."""

        x, y = relative_to_map(pose, report.x_rel, report.y_rel)

        obstacle = MapObstacle(
            x=x,
            y=y,
            radius=report.effective_radius,
            obstacle_id=report.obstacle_id,
        )

        stamp_disk(self.environment, x, y, obstacle.radius + self.margin)

        self._obstacles.append(obstacle)
        self.version += 1

        return obstacle

    def clear(self):
        """Hapus semua obstakel dinamis (grid kembali bersih)."""

        self.environment.grid[:, :] = self._clean_grid
        self._obstacles = []
        self.version += 1

    def list(self):
        return tuple(self._obstacles)

    def __len__(self):
        return len(self._obstacles)
