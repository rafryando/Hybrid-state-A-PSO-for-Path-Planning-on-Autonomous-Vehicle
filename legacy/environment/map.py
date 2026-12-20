
import numpy as np
from PIL import Image


class EnvironmentMap:
    """
    Occupancy grid map.

    Occupancy convention:
        0  = free
        1  = occupied
        -1 = unknown

    Grid convention:
        grid[row, col]
        row = 0 represents the southernmost row.
    """

    def __init__(
        self,
        width,
        height,
        resolution,
        origin_x=0.0,
        origin_y=0.0
    ):
        if width <= 0 or height <= 0:
            raise ValueError("Map dimensions must be positive.")

        if resolution <= 0:
            raise ValueError("Resolution must be positive.")

        self.width = width
        self.height = height
        self.resolution = resolution

        self.origin_x = origin_x
        self.origin_y = origin_y

        # int8 is required because occupancy includes -1 (unknown).
        self.grid = np.zeros(
            (height, width),
            dtype=np.int8
        )

    @classmethod
    def from_pgm(
        cls,
        pgm_path,
        resolution,
        origin_x,
        origin_y,
        negate=0,
        occupied_thresh=0.65,
        free_thresh=0.196
    ):
        """
        Load occupancy grid from a PGM image.

        PGM image rows are flipped vertically so that
        grid row 0 represents the southernmost map row.
        """

        if not (0 <= free_thresh < occupied_thresh <= 1):
            raise ValueError("Invalid occupancy thresholds.")

        image = Image.open(pgm_path).convert("L")
        image_array = np.asarray(image, dtype=np.uint8)

        height, width = image_array.shape

        # Convert image intensity to occupancy probability.
        intensity = image_array.astype(np.float32) / 255.0

        if negate:
            occupancy_probability = intensity
        else:
            occupancy_probability = 1.0 - intensity

        # ROS map convention: flip image vertically.
        occupancy_probability = occupancy_probability[::-1, :]

        # Create occupancy grid.
        occupancy_grid = np.full(
            (height, width),
            -1,
            dtype=np.int8
        )

        occupancy_grid[
            occupancy_probability > occupied_thresh
        ] = 1

        occupancy_grid[
            occupancy_probability < free_thresh
        ] = 0

        # Initialize map object.
        env_map = cls(
            width=width,
            height=height,
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y
        )

        env_map.grid = occupancy_grid

        return env_map

    def world_to_grid(self, x, y):
        """
        Convert world coordinates (meters) to grid coordinates.

        Returns:
            col, row
        """

        col = int(np.floor(
            (x - self.origin_x) / self.resolution
        ))

        row = int(np.floor(
            (y - self.origin_y) / self.resolution
        ))

        return col, row

    def grid_to_world(self, col, row):
        """
        Convert grid coordinates to the center
        of the corresponding cell in world coordinates.
        """

        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution

        return x, y

    def add_obstacle(self, x1, y1, x2, y2):
        """Add a rectangular obstacle using grid coordinates."""

        if not (
            0 <= x1 < x2 <= self.width
            and 0 <= y1 < y2 <= self.height
        ):
            raise ValueError("Obstacle coordinates are outside map bounds.")

        self.grid[y1:y2, x1:x2] = 1

    def get_occupancy(self, col, row):
        """
        Return occupancy value of a grid cell.

        Returns:
            0  = free
            1  = occupied
            -1 = unknown
        """

        if not (0 <= col < self.width):
            return -1

        if not (0 <= row < self.height):
            return -1

        return int(self.grid[row, col])

    def is_occupied(self, col, row, unknown_is_occupied=True):
        """Check whether a grid cell is occupied."""

        occupancy = self.get_occupancy(col, row)

        if occupancy == -1:
            return unknown_is_occupied

        return occupancy == 1

    def is_world_occupied(self, x, y, unknown_is_occupied=True):
        """Check occupancy using world coordinates in meters."""

        col, row = self.world_to_grid(x, y)

        return self.is_occupied(
            col,
            row,
            unknown_is_occupied
        )

    def get_grid(self):
        """Return the occupancy grid."""

        return self.grid
