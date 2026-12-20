
import math

import config
import visualize_hybrid_astar_trajectory as v

from environment.map import EnvironmentMap
from planning.collision_checker import CollisionChecker
from planning.motion_primitives import MotionPrimitiveGenerator
from planning.state import VehicleState


# ============================================================
# Regression: a gap wider than the vehicle but narrower than its
# diagonal must stay open in the grid heuristic.
#
# Golf cart 2.30 x 1.20 m, safety margin 0.05 m:
#   inscribed radius     = 0.65 m -> needs a gap > 1.30 m
#   circumscribed radius = 1.36 m -> would need a gap > 2.72 m
# The wall below leaves a 2.0 m gap, which the vehicle can pass
# driving straight through.
# ============================================================

RESOLUTION = 0.1
WALL_X_M = 15.0
GAP_CENTER_Y_M = 10.0
GAP_WIDTH_M = 2.0


def create_wall_environment():

    environment = EnvironmentMap(
        width=300,      # 30 m
        height=200,     # 20 m
        resolution=RESOLUTION
    )

    wall_col = int(WALL_X_M / RESOLUTION)
    gap_lo = int((GAP_CENTER_Y_M - GAP_WIDTH_M / 2.0) / RESOLUTION)
    gap_hi = int((GAP_CENTER_Y_M + GAP_WIDTH_M / 2.0) / RESOLUTION)

    environment.grid[:, wall_col:wall_col + 3] = 1
    environment.grid[gap_lo:gap_hi, wall_col:wall_col + 3] = 0

    return environment


def create_planner(environment):

    checker = CollisionChecker(
        environment=environment,
        vehicle_length=config.SIM_VEHICLE_LENGTH,
        vehicle_width=config.SIM_VEHICLE_WIDTH,
        safety_margin=v.SAFETY_MARGIN
    )

    generator = MotionPrimitiveGenerator(
        speed=v.PRIMITIVE_SPEED,
        duration=v.PRIMITIVE_DURATION,
        rotation_rate=v.PRIMITIVE_ROTATION_RATE,
        diagonal_angles=v.PRIMITIVE_DIAGONAL_ANGLES
    )

    sequence_validator = v.create_sequence_validator(
        v.create_vehicle_model()
    )

    return v.create_planner(
        generator,
        checker,
        sequence_validator,
        environment
    )


def test_heuristic_keeps_vehicle_width_gap_open():

    environment = create_wall_environment()

    planner = create_planner(environment)

    reachable = planner.grid_heuristic.compute(
        (5.0, GAP_CENTER_Y_M),
        (25.0, GAP_CENTER_Y_M)
    )

    assert reachable

    # Straight through the gap: 20 m, not a detour.
    assert planner.grid_heuristic.start_distance < 21.0, (
        planner.grid_heuristic.start_distance
    )


def test_planner_drives_through_vehicle_width_gap():

    environment = create_wall_environment()

    planner = create_planner(environment)

    start = VehicleState(
        x=5.0,
        y=GAP_CENTER_Y_M,
        theta=0.0,
        steering_angles=v.INITIAL_STEERING
    )

    goal = VehicleState(
        x=25.0,
        y=GAP_CENTER_Y_M,
        theta=0.0
    )

    path = planner.search(start, goal)

    assert path is not None

    crossing = [
        node.state for node in path
        if abs(node.state.x - WALL_X_M) < 1.5
    ]

    assert crossing

    assert all(
        abs(state.y - GAP_CENTER_Y_M) < GAP_WIDTH_M / 2.0
        for state in crossing
    )

    assert planner.iterations < 500, planner.iterations
