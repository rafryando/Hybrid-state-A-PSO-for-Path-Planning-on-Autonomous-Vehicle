import heapq
import math

import numpy as np


class GridDistanceHeuristic:
    """
    Heuristik sadar halangan untuk Hybrid A*.

    Dijkstra 8-tetangga dijalankan SEKALI per pencarian, dari sel goal
    ke seluruh sel bebas (sudah dierosi sebesar radius footprint) di
    sekitar start. Hasilnya adalah jarak lintasan terpendek pada grid
    hunian (m), yang mengabaikan heading dan kinematika.

    Nilai heuristik:

        h(x, y) = max(jarak_euclid, jarak_grid)

    Sel yang belum diselesaikan Dijkstra memiliki jarak sebenarnya
    >= radius_pencarian, sehingga radius itu dipakai sebagai batas bawah.

    Catatan: jarak 8-tetangga dapat melebihi jarak kontinu sebesar
    maksimum sekitar 8%, sehingga heuristik ini tidak sepenuhnya
    admissible. Hal ini ditoleransi karena pencarian memakai bobot > 1.
    """

    NEIGHBORS = (
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (-1, -1, math.sqrt(2.0)),
    )

    def __init__(
        self,
        environment,
        inflation_radius,
        extra_radius=15.0,
        max_cells=900_000,
    ):

        if inflation_radius < 0 or not math.isfinite(inflation_radius):
            raise ValueError("inflation_radius must be non-negative.")

        self.environment = environment
        self.resolution = float(environment.resolution)
        self.extra_radius = float(extra_radius)
        self.max_cells = int(max_cells)

        grid = environment.get_grid()

        free = grid == 0

        radius_cells = int(
            math.ceil(inflation_radius / self.resolution)
        )

        self.free = self._erode(free, radius_cells)

        self.field = None
        self.origin_cell = (0, 0)
        self.radius_limit = 0.0
        self.start_distance = math.inf
        self.reachable = False
        self.settled_cells = 0

    # =====================================================
    # EROSI
    # =====================================================

    @staticmethod
    def _erode(free, radius_cells):

        eroded = free.copy()

        for _ in range(radius_cells):

            shrunk = eroded.copy()

            shrunk[1:, :] &= eroded[:-1, :]
            shrunk[:-1, :] &= eroded[1:, :]
            shrunk[:, 1:] &= eroded[:, :-1]
            shrunk[:, :-1] &= eroded[:, 1:]

            eroded = shrunk

        return eroded

    # =====================================================
    # SEL TERDEKAT YANG BEBAS
    # =====================================================

    def _nearest_free_cell(self, col, row, search_radius=6):

        height, width = self.free.shape

        if (
            0 <= col < width
            and 0 <= row < height
            and self.free[row, col]
        ):
            return col, row

        best = None
        best_distance = math.inf

        for dr in range(-search_radius, search_radius + 1):
            for dc in range(-search_radius, search_radius + 1):

                c = col + dc
                r = row + dr

                if not (0 <= c < width and 0 <= r < height):
                    continue

                if not self.free[r, c]:
                    continue

                distance = math.hypot(dc, dr)

                if distance < best_distance:
                    best_distance = distance
                    best = (c, r)

        return best

    # =====================================================
    # PERHITUNGAN MEDAN JARAK
    # =====================================================

    def compute(self, start_xy, goal_xy):
        """
        Hitung medan jarak dari goal.

        Returns:
            True  jika start terjangkau pada grid.
            False jika start tidak terjangkau dalam batas pencarian.
        """

        env = self.environment

        goal_col, goal_row = env.world_to_grid(*goal_xy)
        start_col, start_row = env.world_to_grid(*start_xy)

        seed = self._nearest_free_cell(goal_col, goal_row)
        start_seed = self._nearest_free_cell(start_col, start_row)

        height, width = self.free.shape

        self.field = {}
        self.reachable = False
        self.start_distance = math.inf
        self.settled_cells = 0

        if seed is None or start_seed is None:
            self.radius_limit = 0.0
            return False

        free = self.free
        field = self.field
        neighbors = self.NEIGHBORS
        resolution = self.resolution

        field[seed] = 0.0

        queue = [(0.0, seed[0], seed[1])]

        limit_cells = math.inf
        settled = {}

        while queue:

            distance, col, row = heapq.heappop(queue)

            if distance > field.get((col, row), math.inf):
                continue

            if distance > limit_cells:
                break

            settled[(col, row)] = distance

            if (col, row) == start_seed and not self.reachable:

                self.reachable = True

                self.start_distance = distance * resolution

                limit_cells = (
                    distance
                    + self.extra_radius / resolution
                )

            if len(settled) > self.max_cells and not self.reachable:
                break

            for dc, dr, step in neighbors:

                c = col + dc
                r = row + dr

                if not (0 <= c < width and 0 <= r < height):
                    continue

                if not free[r, c]:
                    continue

                new_distance = distance + step

                if new_distance < field.get((c, r), math.inf):

                    field[(c, r)] = new_distance

                    heapq.heappush(queue, (new_distance, c, r))

        self.field = {
            cell: value * resolution
            for cell, value in settled.items()
        }

        self.settled_cells = len(self.field)

        # Batas bawah untuk sel yang tidak diselesaikan.
        if self.reachable:
            self.radius_limit = (
                self.start_distance + self.extra_radius
            )
        else:
            self.radius_limit = math.inf

        return self.reachable

    # =====================================================
    # LOOKUP
    # =====================================================

    def distance(self, x, y, goal_x, goal_y):

        euclid = math.hypot(goal_x - x, goal_y - y)

        if self.field is None:
            return euclid

        col, row = self.environment.world_to_grid(x, y)

        value = self.field.get((col, row))

        if value is None:

            # Tidak diselesaikan: jarak sebenarnya >= radius_limit
            # (jika terjangkau) atau tak terhingga.
            if self.reachable:
                return max(euclid, self.radius_limit)

            return euclid

        return max(euclid, value)
