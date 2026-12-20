
import json
import math

from dataclasses import dataclass
from pathlib import Path

from environment.map import EnvironmentMap


@dataclass(frozen=True)
class CampusCheckpoint:
    """
    Representasi satu checkpoint pada peta kampus.
    Koordinat x dan y menggunakan sistem koordinat dunia (meter).
    """

    id: int
    x: float
    y: float
    latitude: float
    longitude: float
    description: str


class CampusData:
    """
    Mengintegrasikan occupancy grid PGM dan checkpoint JSON.
    """

    def __init__(self, environment, checkpoints, metadata):
        self.environment = environment
        self.checkpoints = checkpoints
        self.metadata = metadata

    @classmethod
    def load(
        cls,
        map_path,
        nodes_path,
        negate=0,
        occupied_thresh=0.65,
        free_thresh=0.196
    ):
        """
        Memuat campus_map.pgm dan campus_nodes.json.
        """

        map_path = Path(map_path)
        nodes_path = Path(nodes_path)

        # -------------------------------------------------
        # 1. Validasi file
        # -------------------------------------------------

        if not map_path.exists():
            raise FileNotFoundError(
                f"Map file tidak ditemukan: {map_path}"
            )

        if not nodes_path.exists():
            raise FileNotFoundError(
                f"Nodes file tidak ditemukan: {nodes_path}"
            )

        # -------------------------------------------------
        # 2. Membaca metadata JSON
        # -------------------------------------------------

        with nodes_path.open("r", encoding="utf-8") as file:
            data = json.load(file)

        if "metadata" not in data:
            raise ValueError(
                "Struktur JSON tidak memiliki bagian metadata."
            )

        if "map" not in data["metadata"]:
            raise ValueError(
                "metadata JSON tidak memiliki informasi map."
            )

        if "nodes" not in data:
            raise ValueError(
                "Struktur JSON tidak memiliki bagian nodes."
            )

        metadata = data["metadata"]
        map_metadata = metadata["map"]

        required_map_fields = [
            "resolution",
            "origin_x",
            "origin_y"
        ]

        for field in required_map_fields:
            if field not in map_metadata:
                raise ValueError(
                    f"Metadata map tidak memiliki field: {field}"
                )

        resolution = float(map_metadata["resolution"])
        origin_x = float(map_metadata["origin_x"])
        origin_y = float(map_metadata["origin_y"])

        if not all(
            math.isfinite(value)
            for value in [resolution, origin_x, origin_y]
        ):
            raise ValueError("Metadata map mengandung nilai non-finite.")

        if resolution <= 0:
            raise ValueError("Resolution harus lebih besar dari nol.")

        # -------------------------------------------------
        # 3. Memuat occupancy grid PGM
        # -------------------------------------------------

        environment = EnvironmentMap.from_pgm(
            pgm_path=str(map_path),
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            negate=negate,
            occupied_thresh=occupied_thresh,
            free_thresh=free_thresh
        )

        # -------------------------------------------------
        # 4. Membaca checkpoint
        # -------------------------------------------------

        checkpoints = {}

        for node in data["nodes"]:

            required_node_fields = [
                "id",
                "x",
                "y",
                "lat",
                "lon",
                "keterangan"
            ]

            for field in required_node_fields:
                if field not in node:
                    raise ValueError(
                        f"Checkpoint tidak memiliki field: {field}"
                    )

            checkpoint_id = int(node["id"])

            if checkpoint_id in checkpoints:
                raise ValueError(
                    f"Checkpoint ID duplikat: {checkpoint_id}"
                )

            x = float(node["x"])
            y = float(node["y"])
            latitude = float(node["lat"])
            longitude = float(node["lon"])

            if not all(
                math.isfinite(value)
                for value in [x, y, latitude, longitude]
            ):
                raise ValueError(
                    f"Checkpoint {checkpoint_id} mengandung nilai non-finite."
                )

            checkpoints[checkpoint_id] = CampusCheckpoint(
                id=checkpoint_id,
                x=x,
                y=y,
                latitude=latitude,
                longitude=longitude,
                description=str(node["keterangan"])
            )

        if not checkpoints:
            raise ValueError("Tidak ada checkpoint yang berhasil dimuat.")

        return cls(
            environment=environment,
            checkpoints=checkpoints,
            metadata=metadata
        )

    def get_checkpoint(self, checkpoint_id):
        """
        Mengambil checkpoint berdasarkan ID.
        """

        checkpoint_id = int(checkpoint_id)

        if checkpoint_id not in self.checkpoints:
            raise KeyError(
                f"Checkpoint ID {checkpoint_id} tidak ditemukan."
            )

        return self.checkpoints[checkpoint_id]

    def get_checkpoint_grid(self, checkpoint_id):
        """
        Mengonversi koordinat checkpoint dari world ke grid.
        """

        checkpoint = self.get_checkpoint(checkpoint_id)

        return self.environment.world_to_grid(
            checkpoint.x,
            checkpoint.y
        )

    def get_checkpoint_occupancy(self, checkpoint_id):
        """
        Membaca status occupancy pada posisi checkpoint.
        """

        col, row = self.get_checkpoint_grid(checkpoint_id)

        return self.environment.get_occupancy(col, row)
