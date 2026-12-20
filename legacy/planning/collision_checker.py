
import math
import numpy as np


class CollisionChecker:
    """
    Memeriksa tabrakan footprint kendaraan terhadap occupancy grid.

    Sistem koordinat:
    - x, y       : koordinat dunia (meter)
    - theta      : orientasi kendaraan (radian)
    - grid       : grid[row, col]
    - 0          : free
    - 1          : occupied
    - -1         : unknown

    Area unknown dan area di luar peta dianggap berbahaya.
    """

    def __init__(
        self,
        environment,
        vehicle_length,
        vehicle_width,
        safety_margin=0.0
    ):
        if vehicle_length <= 0:
            raise ValueError("Vehicle length must be positive.")

        if vehicle_width <= 0:
            raise ValueError("Vehicle width must be positive.")

        if safety_margin < 0:
            raise ValueError("Safety margin cannot be negative.")

        self.environment = environment
        self.vehicle_length = float(vehicle_length)
        self.vehicle_width = float(vehicle_width)
        self.safety_margin = float(safety_margin)

        self.half_length = (
            self.vehicle_length / 2.0 + self.safety_margin
        )

        self.half_width = (
            self.vehicle_width / 2.0 + self.safety_margin
        )

    def get_vehicle_corners(self, x, y, theta):
        """
        Menghasilkan empat sudut footprint kendaraan
        dalam koordinat dunia.

        Urutan:
        front-left, front-right, rear-right, rear-left.
        """

        local_corners = [
            (self.half_length, self.half_width),
            (self.half_length, -self.half_width),
            (-self.half_length, -self.half_width),
            (-self.half_length, self.half_width)
        ]

        cos_theta = math.cos(theta)
        sin_theta = math.sin(theta)

        world_corners = []

        for local_x, local_y in local_corners:
            world_x = (
                x + local_x * cos_theta - local_y * sin_theta
            )

            world_y = (
                y + local_x * sin_theta + local_y * cos_theta
            )

            world_corners.append((world_x, world_y))

        return world_corners

    @staticmethod
    def polygons_intersect(poly_a, poly_b):
        """
        Separating Axis Theorem (SAT).

        Mengembalikan True jika dua polygon berpotongan
        atau bersentuhan.
        """

        polygons = [poly_a, poly_b]

        for polygon in polygons:
            for i in range(len(polygon)):
                p1 = polygon[i]
                p2 = polygon[(i + 1) % len(polygon)]

                edge_x = p2[0] - p1[0]
                edge_y = p2[1] - p1[1]

                axis_x = -edge_y
                axis_y = edge_x

                if axis_x == 0 and axis_y == 0:
                    continue

                projection_a = [
                    point[0] * axis_x + point[1] * axis_y
                    for point in poly_a
                ]

                projection_b = [
                    point[0] * axis_x + point[1] * axis_y
                    for point in poly_b
                ]

                if (
                    max(projection_a) < min(projection_b)
                    or max(projection_b) < min(projection_a)
                ):
                    return False

        return True

    def is_pose_collision(self, x, y, theta):
        """
        Memeriksa apakah footprint kendaraan pada pose
        (x, y, theta) mengalami tabrakan.

        Returns:
            True  : terjadi tabrakan / area tidak aman
            False : footprint berada pada area bebas
        """

        corners = self.get_vehicle_corners(x, y, theta)

        grid = self.environment.get_grid()
        height, width = grid.shape

        resolution = self.environment.resolution
        origin_x = self.environment.origin_x
        origin_y = self.environment.origin_y

        # Batas dunia peta.
        map_min_x = origin_x
        map_max_x = origin_x + width * resolution
        map_min_y = origin_y
        map_max_y = origin_y + height * resolution

        # Seluruh footprint harus berada di dalam peta.
        for corner_x, corner_y in corners:
            if not (
                map_min_x <= corner_x <= map_max_x
                and map_min_y <= corner_y <= map_max_y
            ):
                return True

        # Bounding box footprint dalam koordinat dunia.
        min_x = min(point[0] for point in corners)
        max_x = max(point[0] for point in corners)
        min_y = min(point[1] for point in corners)
        max_y = max(point[1] for point in corners)

        # Konversi ke indeks grid.
        min_col, min_row = self.environment.world_to_grid(
            min_x, min_y
        )

        max_col, max_row = self.environment.world_to_grid(
            max_x, max_y
        )

        # Include adjacent cells at the lower bounding-box boundaries.
        # SAT will determine whether those cells actually intersect
        # or touch the vehicle footprint.
        min_col = max(0, min_col - 1)
        min_row = max(0, min_row - 1)

        max_col = min(width - 1, max_col)
        max_row = min(height - 1, max_row)

        # Periksa setiap sel yang mungkin bersinggungan
        # dengan footprint kendaraan.
        for row in range(min_row, max_row + 1):
            for col in range(min_col, max_col + 1):

                occupancy = self.environment.get_occupancy(
                    col, row
                )

                # Occupied dan unknown dianggap tidak aman.
                if occupancy != 0:

                    cell_center_x, cell_center_y = (
                        self.environment.grid_to_world(col, row)
                    )

                    half_cell = resolution / 2.0

                    cell_polygon = [
                        (
                            cell_center_x - half_cell,
                            cell_center_y - half_cell
                        ),
                        (
                            cell_center_x + half_cell,
                            cell_center_y - half_cell
                        ),
                        (
                            cell_center_x + half_cell,
                            cell_center_y + half_cell
                        ),
                        (
                            cell_center_x - half_cell,
                            cell_center_y + half_cell
                        )
                    ]

                    if self.polygons_intersect(
                        corners, cell_polygon
                    ):
                        return True

        return False

    def is_path_collision(self, path):
        """
        Memeriksa seluruh pose dalam path.

        Format setiap pose:
            (x, y, theta)

        Returns:
            True  : setidaknya satu pose mengalami tabrakan
            False : seluruh pose bebas tabrakan
        """

        for pose in path:
            if len(pose) != 3:
                raise ValueError(
                    "Each pose must contain (x, y, theta)."
                )

            x, y, theta = pose

            if self.is_pose_collision(x, y, theta):
                return True

        return False
