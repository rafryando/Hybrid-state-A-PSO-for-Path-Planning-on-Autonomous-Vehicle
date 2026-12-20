
import math

from dataclasses import dataclass

from planning.state import VehicleState


@dataclass(frozen=True)
class CampusRoute:
    start_id: int
    goal_id: int
    start_state: VehicleState
    goal_state: VehicleState
    euclidean_distance: float


def build_campus_route(
    campus,
    validator,
    start_id,
    goal_id,
    start_heading=0.0,
    goal_heading=0.0
):
    """
    Membuat pasangan start-goal berdasarkan ID checkpoint.

    Kedua checkpoint harus lolos validasi footprint kendaraan.

    Heading menggunakan radian.
    """

    start_id = int(start_id)
    goal_id = int(goal_id)

    if start_id == goal_id:
        raise ValueError(
            "Start dan goal tidak boleh menggunakan checkpoint yang sama."
        )

    valid_checkpoints = validator.get_valid_checkpoints()

    if start_id not in valid_checkpoints:
        raise ValueError(
            f"Checkpoint start ID {start_id} tidak valid atau tidak ditemukan."
        )

    if goal_id not in valid_checkpoints:
        raise ValueError(
            f"Checkpoint goal ID {goal_id} tidak valid atau tidak ditemukan."
        )

    start = campus.get_checkpoint(start_id)
    goal = campus.get_checkpoint(goal_id)

    if not math.isfinite(start_heading):
        raise ValueError("Start heading harus berupa angka finite.")

    if not math.isfinite(goal_heading):
        raise ValueError("Goal heading harus berupa angka finite.")

    start_state = VehicleState(
        x=start.x,
        y=start.y,
        theta=start_heading
    )

    goal_state = VehicleState(
        x=goal.x,
        y=goal.y,
        theta=goal_heading
    )

    distance = math.hypot(
        goal.x - start.x,
        goal.y - start.y
    )

    return CampusRoute(
        start_id=start_id,
        goal_id=goal_id,
        start_state=start_state,
        goal_state=goal_state,
        euclidean_distance=distance
    )
