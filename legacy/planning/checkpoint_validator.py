
from dataclasses import dataclass

from environment.campus_data import CampusData
from planning.collision_checker import CollisionChecker


@dataclass(frozen=True)
class CheckpointValidationResult:
    checkpoint_id: int
    description: str
    x: float
    y: float
    col: int
    row: int
    center_occupancy: int
    is_center_free: bool
    is_footprint_collision: bool
    is_valid: bool
    reason: str


class CheckpointValidator:
    """
    Memvalidasi kelayakan checkpoint sebagai posisi kendaraan.

    Validasi:
    1. Posisi checkpoint berada di dalam occupancy grid.
    2. Cell titik tengah kendaraan merupakan free cell.
    3. Footprint kendaraan tidak mengalami collision.
    """

    def __init__(
        self,
        campus_data: CampusData,
        vehicle_length: float,
        vehicle_width: float,
        safety_margin: float = 0.0,
        test_orientation: float = 0.0
    ):

        if vehicle_length <= 0:
            raise ValueError("Vehicle length harus positif.")

        if vehicle_width <= 0:
            raise ValueError("Vehicle width harus positif.")

        if safety_margin < 0:
            raise ValueError("Safety margin tidak boleh negatif.")

        self.campus = campus_data
        self.environment = campus_data.environment

        self.test_orientation = test_orientation

        self.collision_checker = CollisionChecker(
            environment=self.environment,
            vehicle_length=vehicle_length,
            vehicle_width=vehicle_width,
            safety_margin=safety_margin
        )

    def validate_checkpoint(self, checkpoint_id: int):
        """
        Memvalidasi satu checkpoint.
        """

        checkpoint = self.campus.get_checkpoint(checkpoint_id)

        x = checkpoint.x
        y = checkpoint.y

        col, row = self.environment.world_to_grid(x, y)

        # ---------------------------------------------
        # 1. Periksa batas peta
        # ---------------------------------------------

        inside_map = (
            0 <= col < self.environment.width
            and
            0 <= row < self.environment.height
        )

        if not inside_map:

            return CheckpointValidationResult(
                checkpoint_id=checkpoint.id,
                description=checkpoint.description,
                x=x,
                y=y,
                col=col,
                row=row,
                center_occupancy=-1,
                is_center_free=False,
                is_footprint_collision=True,
                is_valid=False,
                reason="OUT_OF_MAP"
            )

        # ---------------------------------------------
        # 2. Periksa occupancy titik tengah
        # ---------------------------------------------

        center_occupancy = self.environment.get_occupancy(
            col,
            row
        )

        is_center_free = center_occupancy == 0

        if not is_center_free:

            return CheckpointValidationResult(
                checkpoint_id=checkpoint.id,
                description=checkpoint.description,
                x=x,
                y=y,
                col=col,
                row=row,
                center_occupancy=center_occupancy,
                is_center_free=False,
                is_footprint_collision=True,
                is_valid=False,
                reason="CENTER_NOT_FREE"
            )

        # ---------------------------------------------
        # 3. Periksa footprint kendaraan
        # ---------------------------------------------

        is_collision = self.collision_checker.is_pose_collision(
            x=x,
            y=y,
            theta=self.test_orientation
        )

        if is_collision:

            return CheckpointValidationResult(
                checkpoint_id=checkpoint.id,
                description=checkpoint.description,
                x=x,
                y=y,
                col=col,
                row=row,
                center_occupancy=center_occupancy,
                is_center_free=True,
                is_footprint_collision=True,
                is_valid=False,
                reason="FOOTPRINT_COLLISION"
            )

        # ---------------------------------------------
        # 4. Checkpoint valid
        # ---------------------------------------------

        return CheckpointValidationResult(
            checkpoint_id=checkpoint.id,
            description=checkpoint.description,
            x=x,
            y=y,
            col=col,
            row=row,
            center_occupancy=center_occupancy,
            is_center_free=True,
            is_footprint_collision=False,
            is_valid=True,
            reason="VALID"
        )

    def validate_all(self):
        """
        Memvalidasi seluruh checkpoint yang tersedia.
        """

        results = {}

        for checkpoint_id in sorted(self.campus.checkpoints):

            results[checkpoint_id] = self.validate_checkpoint(
                checkpoint_id
            )

        return results

    def get_valid_checkpoints(self):
        """
        Mengembalikan checkpoint yang lolos seluruh validasi.
        """

        results = self.validate_all()

        return {
            checkpoint_id: result
            for checkpoint_id, result in results.items()
            if result.is_valid
        }

    def get_invalid_checkpoints(self):
        """
        Mengembalikan checkpoint yang gagal validasi.
        """

        results = self.validate_all()

        return {
            checkpoint_id: result
            for checkpoint_id, result in results.items()
            if not result.is_valid
        }

    def print_report(self):
        """
        Menampilkan laporan validasi seluruh checkpoint.
        """

        results = self.validate_all()

        valid_count = 0
        invalid_count = 0

        print("\n" + "=" * 75)
        print("             CAMPUS CHECKPOINT VALIDATION REPORT")
        print("=" * 75)

        print(
            f"{'ID':<5}"
            f"{'CHECKPOINT':<28}"
            f"{'CENTER':<12}"
            f"{'FOOTPRINT':<14}"
            f"{'STATUS':<12}"
        )

        print("-" * 75)

        for checkpoint_id, result in results.items():

            center_status = (
                "FREE" if result.is_center_free else "BLOCKED"
            )

            footprint_status = (
                "COLLISION"
                if result.is_footprint_collision
                else "CLEAR"
            )

            final_status = (
                "VALID" if result.is_valid else "INVALID"
            )

            if result.is_valid:
                valid_count += 1
            else:
                invalid_count += 1

            print(
                f"{checkpoint_id:<5}"
                f"{result.description[:26]:<28}"
                f"{center_status:<12}"
                f"{footprint_status:<14}"
                f"{final_status:<12}"
            )

        print("-" * 75)

        print(f"Total checkpoints : {len(results)}")
        print(f"Valid checkpoints : {valid_count}")
        print(f"Invalid checkpoints: {invalid_count}")

        print("=" * 75)

        return results
