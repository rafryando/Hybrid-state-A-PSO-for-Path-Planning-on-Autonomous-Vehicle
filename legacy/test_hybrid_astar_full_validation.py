
import math

import config

from environment.map import EnvironmentMap

from vehicle.vehicle_model import VehicleModel

from planning.state import VehicleState
from planning.motion_primitives import MotionPrimitiveGenerator
from planning.motion_primitive_validator import (
    MotionPrimitiveValidator
)
from planning.motion_primitive_transition_validator import (
    MotionPrimitiveTransitionValidator
)
from planning.motion_primitive_sequence_validator import (
    MotionPrimitiveSequenceValidator
)
from planning.collision_checker import CollisionChecker
from planning.hybrid_astar import HybridAStar


# ============================================================
# TEST CONFIGURATION
# ============================================================

MAP_WIDTH = 80
MAP_HEIGHT = 60
MAP_RESOLUTION = 0.1

SAFETY_MARGIN = 0.05

# Fixed footprint for these planner-mechanics tests. The scenarios
# below (8 x 6 m map, obstacles at known cells, boundary contact at
# x = 0.70 m) are sized for a 0.60 x 0.40 m body, so they must not
# follow config.SIM_VEHICLE_* when the target vehicle changes.
TEST_VEHICLE_LENGTH = 0.60
TEST_VEHICLE_WIDTH = 0.40

STEERING_TRANSITION_TIME = 4.0

MAX_ITERATIONS = 3000

INITIAL_STEERING = (
    0.0,
    0.0,
    0.0,
    0.0
)

WHEEL_NAMES = ("FL", "FR", "RL", "RR")


# ============================================================
# ENVIRONMENT FACTORY
# ============================================================

def create_environment():

    return EnvironmentMap(
        width=MAP_WIDTH,
        height=MAP_HEIGHT,
        resolution=MAP_RESOLUTION,
        origin_x=0.0,
        origin_y=0.0
    )


def create_collision_checker(environment):

    return CollisionChecker(
        environment=environment,
        vehicle_length=TEST_VEHICLE_LENGTH,
        vehicle_width=TEST_VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN
    )


# ============================================================
# VEHICLE VALIDATION PIPELINE
# ============================================================

def create_sequence_validator(
    max_translational_speed=None,
    max_yaw_rate=None
):

    vehicle_model = VehicleModel(
        wheelbase=config.SIM_WHEELBASE,
        track_width=config.SIM_TRACK_WIDTH,
        wheel_radius=config.SIM_WHEEL_RADIUS,
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        max_wheel_angular_speed=config.SIM_MAX_WHEEL_SPEED
    )

    primitive_validator = MotionPrimitiveValidator(
        vehicle_model=vehicle_model,
        max_yaw_rate=(
            max_yaw_rate
            if max_yaw_rate is not None
            else config.SIM_MAX_YAW_RATE
        ),
        max_translational_speed=(
            max_translational_speed
            if max_translational_speed is not None
            else config.SIM_MAX_TRANSLATIONAL_SPEED
        )
    )

    transition_validator = MotionPrimitiveTransitionValidator(
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        require_vehicle_stopped=True
    )

    return MotionPrimitiveSequenceValidator(
        primitive_validator=primitive_validator,
        transition_validator=transition_validator
    )


# ============================================================
# HYBRID A* FACTORY
# ============================================================

def create_planner(
    generator,
    environment,
    sequence_validator,
    max_iterations=MAX_ITERATIONS
):

    checker = create_collision_checker(environment)

    planner = HybridAStar(
        motion_generator=generator,
        collision_checker=checker,
        collision_check_step=MAP_RESOLUTION / 2.0,
        goal_position_tolerance=0.05,
        goal_orientation_tolerance=math.radians(5.0),
        max_iterations=max_iterations,
        rotation_cost_radius=0.5,
        sequence_validator=sequence_validator,
        steering_transition_time=STEERING_TRANSITION_TIME,
        enable_steering_validation=True
    )

    return planner


# ============================================================
# STATE AND PRIMITIVE HELPERS
# ============================================================

def create_start_state(x, y, theta=0.0):

    return VehicleState(
        x=x,
        y=y,
        theta=theta,
        steering_angles=INITIAL_STEERING
    )


def create_goal_state(x, y, theta=0.0):

    return VehicleState(
        x=x,
        y=y,
        theta=theta
    )


def get_successor_by_direction(
    generator,
    state,
    direction
):

    for successor, primitive in (
        generator.generate_all_successors(state)
    ):

        if primitive.direction == direction:

            return successor, primitive

    raise AssertionError(
        f"Motion primitive '{direction}' was not found."
    )


def generate_target_from_primitives(
    generator,
    start,
    directions
):

    current_state = start

    for direction in directions:

        current_state, _ = get_successor_by_direction(
            generator,
            current_state,
            direction
        )

    return create_goal_state(
        current_state.x,
        current_state.y,
        current_state.theta
    )


# ============================================================
# FULL PATH VALIDATION
# ============================================================

def assert_integrated_path(
    path,
    planner,
    sequence_validator,
    collision_checker
):

    assert path is not None
    assert len(path) >= 2

    # Check all node states and steering configurations.

    for index, node in enumerate(path):

        state = node.state

        assert state.has_steering_configuration, (
            f"Node {index} has no steering configuration."
        )

        angles = state.steering_dict

        assert set(angles.keys()) == set(WHEEL_NAMES)

        for angle in angles.values():

            assert math.isfinite(angle)

            assert (
                abs(angle)
                <= config.SIM_MAX_STEERING_ANGLE + 1e-9
            )

        assert not collision_checker.is_pose_collision(
            state.x,
            state.y,
            state.theta
        ), (
            f"Node {index} collides with the environment."
        )

    # Revalidate every primitive transition using
    # the actual sequence validator.

    for index in range(1, len(path)):

        previous_state = path[index - 1].state
        current_node = path[index]

        primitive = current_node.primitive

        assert primitive is not None, (
            f"Node {index} has no associated primitive."
        )

        validation = sequence_validator.validate_sequence(
            primitives=[primitive],
            initial_steering_angles=(
                previous_state.steering_dict
            ),
            transition_time=STEERING_TRANSITION_TIME,
            vehicle_stopped=True
        )

        assert validation["feasible"], (
            f"Primitive at node {index} failed "
            f"revalidation: {validation['violations']}"
        )

        expected_angles = validation["final_steering_angles"]
        actual_angles = current_node.state.steering_dict

        for wheel in WHEEL_NAMES:

            assert math.isclose(
                expected_angles[wheel],
                actual_angles[wheel],
                rel_tol=0.0,
                abs_tol=1e-9
            ), (
                f"Steering propagation mismatch at "
                f"node {index}, wheel {wheel}."
            )

        assert not planner.is_motion_collision(
            start_state=previous_state,
            end_state=current_node.state,
            primitive=current_node.primitive
        ), (
            f"Motion segment {index - 1} -> {index} "
            "has a collision."
        )

    assert planner.validate_path(path)

    return True


# ============================================================
# TEST 1
# FREE MAP: FULL VALIDATION
# ============================================================

def test_full_validation_free_map():

    environment = create_environment()

    generator = MotionPrimitiveGenerator()

    sequence_validator = create_sequence_validator()

    start = create_start_state(
        x=1.0,
        y=1.0
    )

    target, _ = get_successor_by_direction(
        generator,
        start,
        "forward"
    )

    goal = create_goal_state(
        target.x,
        target.y,
        target.theta
    )

    planner = create_planner(
        generator,
        environment,
        sequence_validator
    )

    checker = planner.collision_checker

    assert not checker.is_pose_collision(
        start.x,
        start.y,
        start.theta
    )

    path = planner.search(start, goal)

    assert_integrated_path(
        path,
        planner,
        sequence_validator,
        checker
    )

    statistics = planner.get_statistics()

    assert statistics["expanded_nodes"] > 0

    print("[PASS] Free-map full validation")

    print("[INFO] Path nodes:", len(path))

    print("[INFO] Statistics:", statistics)


# ============================================================
# TEST 2
# OBSTACLE AVOIDANCE WITH KINEMATIC VALIDATION
# ============================================================

def test_combined_obstacle_avoidance():

    environment = create_environment()

    # Obstacle occupies:
    # x = 2.2 to 2.8 m
    # y = 1.8 to 2.2 m

    environment.add_obstacle(
        x1=22,
        y1=18,
        x2=28,
        y2=22
    )

    generator = MotionPrimitiveGenerator()

    sequence_validator = create_sequence_validator()

    start = create_start_state(
        x=1.0,
        y=2.0
    )

    # Construct a reachable target:
    # crab-left first, then forward six times.
    #
    # The reference sequence passes above the obstacle.

    directions = (
        ["crab_left"]
        + ["forward"] * 6
    )

    goal = generate_target_from_primitives(
        generator,
        start,
        directions
    )

    planner = create_planner(
        generator,
        environment,
        sequence_validator
    )

    checker = planner.collision_checker

    assert not checker.is_pose_collision(
        start.x,
        start.y,
        start.theta
    )

    assert not checker.is_pose_collision(
        goal.x,
        goal.y,
        goal.theta
    )

    # Verify that a direct forward movement is blocked.

    direct_successor, _ = get_successor_by_direction(
        generator,
        start,
        "forward"
    )

    # Continue forward until the obstacle is reached.
    for _ in range(3):

        direct_successor, _ = get_successor_by_direction(
            generator,
            direct_successor,
            "forward"
        )

        if checker.is_pose_collision(
            direct_successor.x,
            direct_successor.y,
            direct_successor.theta
        ):
            break

    path = planner.search(start, goal)

    assert_integrated_path(
        path,
        planner,
        sequence_validator,
        checker
    )

    statistics = planner.get_statistics()

    assert statistics["collision_rejections"] > 0, (
        "Expected at least one colliding successor "
        "to be rejected."
    )

    print("[PASS] Combined obstacle avoidance")

    print("[INFO] Path nodes:", len(path))

    print(
        "[INFO] Collision rejections:",
        statistics["collision_rejections"]
    )

    print(
        "[INFO] Kinematic rejections:",
        statistics["kinematic_rejections"]
    )


# ============================================================
# TEST 3
# COLLIDING INITIAL POSE
# ============================================================

def test_colliding_initial_pose_rejected():

    environment = create_environment()

    # Obstacle overlaps the initial vehicle footprint.

    environment.add_obstacle(
        x1=8,
        y1=8,
        x2=12,
        y2=12
    )

    generator = MotionPrimitiveGenerator()

    sequence_validator = create_sequence_validator()

    planner = create_planner(
        generator,
        environment,
        sequence_validator
    )

    start = create_start_state(
        x=1.0,
        y=1.0
    )

    goal = create_goal_state(
        x=3.0,
        y=1.0
    )

    assert planner.collision_checker.is_pose_collision(
        start.x,
        start.y,
        start.theta
    )

    path = planner.search(start, goal)

    assert path is None

    assert planner.iterations == 0

    print("[PASS] Colliding initial pose rejected")


# ============================================================
# TEST 4
# INTERMEDIATE MOTION COLLISION
# ============================================================

def test_intermediate_collision_detection():

    environment = create_environment()

    environment.add_obstacle(
        x1=22,
        y1=8,
        x2=28,
        y2=12
    )

    generator = MotionPrimitiveGenerator()

    sequence_validator = create_sequence_validator()

    planner = create_planner(
        generator,
        environment,
        sequence_validator
    )

    start = create_goal_state(
        x=1.0,
        y=1.0,
        theta=0.0
    )

    end = create_goal_state(
        x=4.0,
        y=1.0,
        theta=0.0
    )

    checker = planner.collision_checker

    assert not checker.is_pose_collision(
        start.x,
        start.y,
        start.theta
    )

    assert not checker.is_pose_collision(
        end.x,
        end.y,
        end.theta
    )

    assert planner.is_motion_collision(
        start,
        end
    )

    print(
        "[PASS] Collision detected between free endpoints"
    )


# ============================================================
# TEST 5
# KINEMATICALLY INFEASIBLE SUCCESSORS
# ============================================================

def test_kinematic_rejection_with_collision_checker():

    environment = create_environment()

    # Translational primitive speed is deliberately
    # higher than the configured vehicle limit.

    generator = MotionPrimitiveGenerator(
        speed=0.75
    )

    sequence_validator = create_sequence_validator(
        max_translational_speed=0.50
    )

    start = create_start_state(
        x=1.0,
        y=1.0
    )

    goal = create_goal_state(
        x=3.0,
        y=1.0
    )

    planner = create_planner(
        generator,
        environment,
        sequence_validator,
        max_iterations=60
    )

    path = planner.search(start, goal)

    statistics = planner.get_statistics()

    assert path is None

    assert statistics["kinematic_rejections"] > 0

    print(
        "[PASS] Kinematically infeasible successors rejected"
    )

    print(
        "[INFO] Kinematic rejections:",
        statistics["kinematic_rejections"]
    )

    print(
        "[INFO] Collision rejections:",
        statistics["collision_rejections"]
    )


# ============================================================
# TEST 6
# UNKNOWN OCCUPANCY IS UNSAFE
# ============================================================

def test_unknown_occupancy_rejected():

    environment = create_environment()

    # Mark cells underneath the initial footprint as unknown.

    environment.grid[8:12, 8:12] = -1

    generator = MotionPrimitiveGenerator()

    sequence_validator = create_sequence_validator()

    planner = create_planner(
        generator,
        environment,
        sequence_validator
    )

    start = create_start_state(
        x=1.0,
        y=1.0
    )

    goal = create_goal_state(
        x=3.0,
        y=1.0
    )

    assert planner.collision_checker.is_pose_collision(
        start.x,
        start.y,
        start.theta
    )

    path = planner.search(start, goal)

    assert path is None

    print(
        "[PASS] Unknown occupancy treated as unsafe"
    )


# ============================================================
# TEST 7
# FOOTPRINT TOUCHING GRID-BOUNDARY OBSTACLE
# ============================================================

def test_grid_boundary_contact():

    environment = create_environment()

    checker = create_collision_checker(environment)

    # Vehicle length = 0.60 m.
    # Safety margin = 0.05 m.
    # Half-length = 0.35 m.
    #
    # At x = 1.05 m, the left footprint boundary
    # is exactly x = 0.70 m.
    #
    # Occupied cell (col=6) occupies x=[0.60, 0.70].
    # The cell touches the vehicle footprint.

    environment.grid[8, 6] = 1

    collision = checker.is_pose_collision(
        x=1.05,
        y=1.0,
        theta=0.0
    )

    assert collision, (
        "Grid-boundary contact was not detected."
    )

    print(
        "[PASS] Obstacle contact at grid boundary detected"
    )


# ============================================================
# MAIN TEST RUNNER
# ============================================================

def run_tests():

    tests = [
        (
            "Free-map full validation",
            test_full_validation_free_map
        ),
        (
            "Combined obstacle avoidance",
            test_combined_obstacle_avoidance
        ),
        (
            "Colliding initial pose",
            test_colliding_initial_pose_rejected
        ),
        (
            "Intermediate collision detection",
            test_intermediate_collision_detection
        ),
        (
            "Kinematic rejection with collision checker",
            test_kinematic_rejection_with_collision_checker
        ),
        (
            "Unknown occupancy rejection",
            test_unknown_occupancy_rejected
        ),
        (
            "Grid-boundary contact",
            test_grid_boundary_contact
        )
    ]

    passed = 0
    failed = 0

    print("=" * 72)
    print("HYBRID A* FULL VALIDATION INTEGRATION TEST")
    print("=" * 72)

    for name, test_function in tests:

        print()
        print(f"TEST: {name}")

        try:

            test_function()

            passed += 1

        except Exception as error:

            failed += 1

            print(
                f"[FAIL] {name}: "
                f"{type(error).__name__}: {error}"
            )

    print()
    print("=" * 72)
    print("FULL VALIDATION TEST SUMMARY")
    print("=" * 72)

    print(f"Passed : {passed}/{len(tests)}")
    print(f"Failed : {failed}/{len(tests)}")

    if failed == 0:

        print(
            "ALL HYBRID A* FULL VALIDATION TESTS PASSED!"
        )

    else:

        print(
            "SOME TESTS FAILED. "
            "CHECK THE ERROR MESSAGES ABOVE."
        )

        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
