
import math

import config

from environment.map import EnvironmentMap

from vehicle.vehicle_model import VehicleModel

from planning.state import VehicleState
from planning.node import HybridAStarNode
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

from planning.trajectory_builder import (
    Trajectory,
    TrajectoryPoint,
    TrajectoryBuilder
)

from planning.trajectory_validator import (
    TrajectoryValidator
)

from planning.collision_checker import (
    CollisionChecker
)


# ============================================================
# TEST CONFIGURATION
# ============================================================

INITIAL_STEERING = (
    0.0,
    0.0,
    0.0,
    0.0
)

TRANSITION_TIME = 4.0

SAMPLE_PERIOD = 0.1

COLLISION_STEP = 0.05

SAFETY_MARGIN = 0.05

# Start pose kept >= 2.5 m from the 10 m map edge so a
# golf-cart-sized footprint (2.3 x 1.2 m) can also rotate in place.
START_X = 3.0
START_Y = 3.0

WHEEL_NAMES = ("FL", "FR", "RL", "RR")


# ============================================================
# ENVIRONMENT FACTORY
# ============================================================

def create_environment():

    return EnvironmentMap(
        width=100,
        height=100,
        resolution=0.1,
        origin_x=0.0,
        origin_y=0.0
    )


def create_collision_checker(environment):

    return CollisionChecker(
        environment=environment,
        vehicle_length=config.SIM_VEHICLE_LENGTH,
        vehicle_width=config.SIM_VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN
    )


# ============================================================
# VEHICLE AND SEQUENCE VALIDATOR
# ============================================================

def create_sequence_validator(
    max_translational_speed=None,
    max_yaw_rate=None,
    max_wheel_speed=None
):
    """
    Create actual VehicleModel and validation pipeline.

    Optional parameters allow specific constraint tests.
    """

    vehicle = VehicleModel(
        wheelbase=config.SIM_WHEELBASE,
        track_width=config.SIM_TRACK_WIDTH,
        wheel_radius=config.SIM_WHEEL_RADIUS,
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        max_wheel_angular_speed=(
            max_wheel_speed
            if max_wheel_speed is not None
            else config.SIM_MAX_WHEEL_SPEED
        )
    )

    primitive_validator = MotionPrimitiveValidator(
        vehicle_model=vehicle,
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

    sequence_validator = MotionPrimitiveSequenceValidator(
        primitive_validator=primitive_validator,
        transition_validator=transition_validator
    )

    return vehicle, sequence_validator


# ============================================================
# GENERATOR FACTORY
# ============================================================

def create_generator():

    return MotionPrimitiveGenerator()


def find_primitive(generator, direction):

    for primitive in generator.primitives:

        if primitive.direction == direction:
            return primitive

    raise ValueError(
        f"Primitive '{direction}' was not found."
    )


# ============================================================
# CREATE VALID HYBRID A* TEST PATH
# ============================================================

def create_test_path(
    directions,
    generator,
    sequence_validator,
    transition_time=TRANSITION_TIME
):
    """
    Generate a valid HybridAStarNode sequence using
    actual motion primitives and sequence validation.

    Every successor stores the steering configuration
    returned by the actual sequence validator.
    """

    start_state = VehicleState(
        x=START_X,
        y=START_Y,
        theta=0.0,
        steering_angles=INITIAL_STEERING
    )

    start_node = HybridAStarNode(
        state=start_state,
        g_cost=0.0,
        h_cost=0.0
    )

    path = [start_node]

    current_node = start_node

    current_cost = 0.0

    for direction in directions:

        primitive = find_primitive(
            generator,
            direction
        )

        # Validate primitive and steering transition.

        result = sequence_validator.validate_sequence(
            primitives=[primitive],
            initial_steering_angles=(
                current_node.state.steering_dict
            ),
            transition_time=transition_time,
            vehicle_stopped=True
        )

        assert result["feasible"], (
            f"Primitive '{direction}' is infeasible: "
            f"{result['violations']}"
        )

        # Generate successor pose.

        pose = generator.generate_successor(
            current_node.state,
            primitive
        )

        # Propagate actual validated steering configuration.

        final_angles = result["final_steering_angles"]

        steering_tuple = tuple(
            final_angles[wheel]
            for wheel in WHEEL_NAMES
        )

        successor_state = pose.with_steering_angles(
            steering_tuple
        )

        # Geometric cost for test path construction.

        transition_cost = (
            primitive.speed * primitive.duration
            + 0.5
            * abs(primitive.angular_velocity)
            * primitive.duration
        )

        current_cost += transition_cost

        successor_node = HybridAStarNode(
            state=successor_state,
            g_cost=current_cost,
            h_cost=0.0,
            parent=current_node,
            primitive=primitive
        )

        path.append(successor_node)

        current_node = successor_node

    return path


# ============================================================
# CREATE TRAJECTORY
# ============================================================

def create_trajectory(
    directions,
    generator=None,
    sequence_validator=None
):
    """
    Build a trajectory from an actual primitive sequence.
    """

    if generator is None:
        generator = create_generator()

    if sequence_validator is None:

        _, sequence_validator = (
            create_sequence_validator()
        )

    path = create_test_path(
        directions=directions,
        generator=generator,
        sequence_validator=sequence_validator
    )

    builder = TrajectoryBuilder(
        motion_generator=generator,
        sequence_validator=sequence_validator,
        steering_transition_time=TRANSITION_TIME,
        sample_period=SAMPLE_PERIOD
    )

    return builder.build(path)


# ============================================================
# TRAJECTORY VALIDATOR FACTORY
# ============================================================

def create_trajectory_validator(
    vehicle_model,
    collision_checker=None,
    max_translational_speed=None,
    max_yaw_rate=None,
    collision_check_step=COLLISION_STEP
):

    return TrajectoryValidator(
        vehicle_model=vehicle_model,
        max_translational_speed=(
            max_translational_speed
            if max_translational_speed is not None
            else config.SIM_MAX_TRANSLATIONAL_SPEED
        ),
        max_yaw_rate=(
            max_yaw_rate
            if max_yaw_rate is not None
            else config.SIM_MAX_YAW_RATE
        ),
        collision_checker=collision_checker,
        collision_check_step=collision_check_step
    )


# ============================================================
# COMMON RESULT HELPER
# ============================================================

def assert_valid_result(result):

    assert result["valid"], (
        "Trajectory validation failed: "
        f"{result['violations']}"
    )

    assert result["kinematically_feasible"], (
        "Trajectory is not kinematically feasible."
    )


def assert_check_failed(result, check_name):

    assert not result["checks"][check_name]["feasible"], (
        f"Expected '{check_name}' to fail."
    )

    assert not result["valid"], (
        f"Trajectory unexpectedly passed despite "
        f"'{check_name}' violation."
    )


# ============================================================
# TEST 1
# VALID FORWARD TRAJECTORY
# ============================================================

def test_valid_forward_trajectory():

    vehicle, _ = create_sequence_validator()

    trajectory = create_trajectory(
        directions=["forward"]
    )

    environment = create_environment()

    checker = create_collision_checker(
        environment
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle,
        collision_checker=checker
    )

    result = validator.validate(
        trajectory
    )

    assert_valid_result(result)

    assert result["collision_evaluated"]

    assert result["collision_free"] is True

    assert result["checks"]["timestamps"]["feasible"]

    assert result["checks"]["kinematic_consistency"]["feasible"]

    # Initial velocity is zero and the forward primitive
    # starts at 0.5 m/s. The builder must report this jump.

    assert result["has_velocity_discontinuities"]

    assert (
        result["dynamic_feasibility_status"]
        == "NOT_ESTABLISHED"
    )

    print("[PASS] Valid forward trajectory")

    print(
        "[INFO] Validation metrics:",
        result["metrics"]
    )


# ============================================================
# TEST 2
# FORWARD TO CRAB-LEFT
# ============================================================

def test_forward_to_crab_left_trajectory():

    vehicle, _ = create_sequence_validator()

    trajectory = create_trajectory(
        directions=[
            "forward",
            "crab_left"
        ]
    )

    environment = create_environment()

    checker = create_collision_checker(
        environment
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle,
        collision_checker=checker
    )

    result = validator.validate(
        trajectory
    )

    assert_valid_result(result)

    assert result["collision_free"] is True

    assert result["checks"]["steering_angles"]["feasible"]

    assert result["checks"]["steering_rates"]["feasible"]

    assert result["checks"]["wheel_constraints"]["feasible"]

    assert math.isclose(
        trajectory.motion_duration,
        2.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        trajectory.steering_transition_duration,
        1.5,
        abs_tol=1e-9
    )

    assert math.isclose(
        trajectory.duration,
        3.5,
        abs_tol=1e-9
    )

    print(
        "[PASS] Forward-to-crab-left trajectory validation"
    )


# ============================================================
# TEST 3
# ZERO-TURN CCW
# ============================================================

def test_zero_turn_trajectory():

    vehicle, _ = create_sequence_validator()

    trajectory = create_trajectory(
        directions=["zero_turn_ccw"]
    )

    environment = create_environment()

    checker = create_collision_checker(
        environment
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle,
        collision_checker=checker
    )

    result = validator.validate(
        trajectory
    )

    assert_valid_result(result)

    assert result["collision_free"] is True

    assert result["checks"]["wheel_constraints"]["feasible"]

    assert math.isclose(
        result["metrics"]["maximum_absolute_yaw_rate"],
        math.radians(30.0),
        abs_tol=1e-9
    )

    print(
        "[PASS] Zero-turn CCW trajectory validation"
    )

    print(
        "[INFO] Zero-turn remains a simulation-only candidate."
    )


# ============================================================
# TEST 4
# TRANSLATIONAL SPEED VIOLATION
# ============================================================

def test_translational_speed_violation():

    vehicle, _ = create_sequence_validator()

    # 0.75 m/s for 0.1 s produces 0.075 m displacement.
    # This trajectory is kinematically consistent but
    # violates the configured 0.50 m/s speed limit.

    points = (
        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.0,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            phase="initial"
        ),

        TrajectoryPoint(
            x=START_X + 0.075,
            y=START_Y,
            theta=0.0,
            t=0.1,
            vx=0.75,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            primitive_name="forward",
            phase="motion"
        )
    )

    trajectory = Trajectory(
        points=points,
        motion_duration=0.1,
        steering_transition_duration=0.0,
        velocity_discontinuities=tuple()
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle,
        max_translational_speed=0.50
    )

    result = validator.validate(
        trajectory
    )

    assert_check_failed(
        result,
        "velocity_limits"
    )

    assert result["checks"]["kinematic_consistency"]["feasible"]

    print(
        "[PASS] Translational speed violation rejected"
    )


# ============================================================
# TEST 5
# STEERING RATE VIOLATION
# ============================================================

def test_steering_rate_violation():

    vehicle, _ = create_sequence_validator()

    target_angles = (
        math.pi / 2.0,
        math.pi / 2.0,
        math.pi / 2.0,
        math.pi / 2.0
    )

    points = (
        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.0,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            phase="initial"
        ),

        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.1,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=target_angles,
            primitive_name="crab_left",
            phase="steering_transition"
        )
    )

    trajectory = Trajectory(
        points=points,
        motion_duration=0.0,
        steering_transition_duration=0.1,
        velocity_discontinuities=tuple()
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle
    )

    result = validator.validate(
        trajectory
    )

    assert_check_failed(
        result,
        "steering_rates"
    )

    print(
        "[PASS] Steering rate violation rejected"
    )


# ============================================================
# TEST 6
# KINEMATIC CONSISTENCY VIOLATION
# ============================================================

def test_kinematic_inconsistency():

    vehicle, _ = create_sequence_validator()

    # Expected displacement:
    #
    # dx = 0.5 m/s * 0.1 s = 0.05 m
    #
    # Actual displacement:
    #
    # dx = 0.10 m
    #
    # Therefore, the trajectory is inconsistent.

    points = (
        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.0,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            phase="initial"
        ),

        TrajectoryPoint(
            x=START_X + 0.10,
            y=START_Y,
            theta=0.0,
            t=0.1,
            vx=0.5,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            primitive_name="forward",
            phase="motion"
        )
    )

    trajectory = Trajectory(
        points=points,
        motion_duration=0.1,
        steering_transition_duration=0.0,
        velocity_discontinuities=tuple()
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle
    )

    result = validator.validate(
        trajectory
    )

    assert_check_failed(
        result,
        "kinematic_consistency"
    )

    print(
        "[PASS] Kinematic inconsistency detected"
    )


# ============================================================
# TEST 7
# WHEEL ANGULAR SPEED VIOLATION
# ============================================================

def test_wheel_angular_speed_violation():

    # At 0.5 m/s the wheel spins at
    #
    # omega_wheel = 0.5 / SIM_WHEEL_RADIUS
    #
    # Configure a maximum wheel speed 20 % below that value,
    # so the test holds for any configured wheel radius.

    wheel_speed_needed = 0.5 / config.SIM_WHEEL_RADIUS

    wheel_speed_limit = 0.8 * wheel_speed_needed

    vehicle, _ = create_sequence_validator(
        max_wheel_speed=wheel_speed_limit
    )

    points = (
        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.0,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            phase="initial"
        ),

        TrajectoryPoint(
            x=START_X + 0.05,
            y=START_Y,
            theta=0.0,
            t=0.1,
            vx=0.5,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            primitive_name="forward",
            phase="motion"
        )
    )

    trajectory = Trajectory(
        points=points,
        motion_duration=0.1,
        steering_transition_duration=0.0,
        velocity_discontinuities=tuple()
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle,
        max_translational_speed=0.50
    )

    result = validator.validate(
        trajectory
    )

    assert result["checks"]["velocity_limits"]["feasible"]

    assert_check_failed(
        result,
        "wheel_constraints"
    )

    measured_speed = (
        result["metrics"]["maximum_wheel_angular_speed"]
    )

    assert measured_speed > wheel_speed_limit

    print(
        "[PASS] Wheel angular speed violation rejected"
    )

    print(
        "[INFO] Maximum wheel speed:",
        f"{measured_speed:.3f} rad/s"
    )


# ============================================================
# TEST 8
# FOOTPRINT COLLISION
# ============================================================

def test_trajectory_collision():

    vehicle, _ = create_sequence_validator()

    trajectory = create_trajectory(
        directions=["forward"]
    )

    environment = create_environment()

    # Vehicle starts at (3.0, 3.0) m and moves to (3.5, 3.0) m.
    # Front edge incl. safety margin: 4.20 m at start, 4.70 m at end
    # (half length 1.15 m + margin 0.05 m).
    #
    # Obstacle:
    # x = [4.6, 4.8] m
    # y = [2.9, 3.1] m
    #
    # The vehicle footprint overlaps the obstacle near
    # the end of the forward trajectory, not at the start.

    environment.grid[29:31, 46:48] = 1

    checker = create_collision_checker(
        environment
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle,
        collision_checker=checker
    )

    result = validator.validate(
        trajectory
    )

    assert not result["valid"]

    assert result["collision_evaluated"]

    assert result["collision_free"] is False

    assert not result["checks"]["collision_free"]["feasible"]

    print(
        "[PASS] Trajectory footprint collision detected"
    )

    print(
        "[INFO] Collision diagnostics:",
        result["checks"]["collision_free"]["violations"][:3]
    )


# ============================================================
# TEST 9
# TIMESTAMP VIOLATION
# ============================================================

def test_timestamp_violation():

    vehicle, _ = create_sequence_validator()

    points = (
        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.0,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            phase="initial"
        ),

        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.0,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=INITIAL_STEERING,
            phase="initial"
        )
    )

    trajectory = Trajectory(
        points=points,
        motion_duration=0.0,
        steering_transition_duration=0.0,
        velocity_discontinuities=tuple()
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle
    )

    result = validator.validate(
        trajectory
    )

    assert_check_failed(
        result,
        "timestamps"
    )

    print(
        "[PASS] Non-monotonic timestamp rejected"
    )


# ============================================================
# TEST 10
# MISSING STEERING CONFIGURATION
# ============================================================

def test_missing_steering_configuration():

    vehicle, _ = create_sequence_validator()

    points = (
        TrajectoryPoint(
            x=START_X,
            y=START_Y,
            theta=0.0,
            t=0.0,
            vx=0.0,
            vy=0.0,
            omega=0.0,
            steering_angles=None,
            phase="initial"
        ),
    )

    trajectory = Trajectory(
        points=points,
        motion_duration=0.0,
        steering_transition_duration=0.0,
        velocity_discontinuities=tuple()
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle
    )

    result = validator.validate(
        trajectory
    )

    assert_check_failed(
        result,
        "steering_angles"
    )

    print(
        "[PASS] Missing steering configuration rejected"
    )


# ============================================================
# TEST 11
# COLLISION CHECKER NOT PROVIDED
# ============================================================

def test_collision_checker_not_provided():

    vehicle, _ = create_sequence_validator()

    trajectory = create_trajectory(
        directions=["forward"]
    )

    validator = create_trajectory_validator(
        vehicle_model=vehicle,
        collision_checker=None
    )

    result = validator.validate(
        trajectory
    )

    # Other checks must still run.
    assert result["checks"]["timestamps"]["feasible"]

    assert result["kinematically_feasible"]

    # Collision status must remain unknown, not True.
    assert not result["collision_evaluated"]

    assert result["collision_free"] is None

    print(
        "[PASS] Missing collision checker reported as not evaluated"
    )


# ============================================================
# MAIN TEST RUNNER
# ============================================================

def run_tests():

    tests = [
        (
            "Valid forward trajectory",
            test_valid_forward_trajectory
        ),
        (
            "Forward-to-crab-left trajectory",
            test_forward_to_crab_left_trajectory
        ),
        (
            "Zero-turn CCW trajectory",
            test_zero_turn_trajectory
        ),
        (
            "Translational speed violation",
            test_translational_speed_violation
        ),
        (
            "Steering rate violation",
            test_steering_rate_violation
        ),
        (
            "Kinematic inconsistency",
            test_kinematic_inconsistency
        ),
        (
            "Wheel angular speed violation",
            test_wheel_angular_speed_violation
        ),
        (
            "Footprint collision",
            test_trajectory_collision
        ),
        (
            "Timestamp violation",
            test_timestamp_violation
        ),
        (
            "Missing steering configuration",
            test_missing_steering_configuration
        ),
        (
            "Collision checker not provided",
            test_collision_checker_not_provided
        )
    ]

    passed = 0
    failed = 0

    print("=" * 72)
    print("TRAJECTORY VALIDATOR TEST")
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
    print("TRAJECTORY VALIDATOR TEST SUMMARY")
    print("=" * 72)

    print(f"Passed : {passed}/{len(tests)}")
    print(f"Failed : {failed}/{len(tests)}")

    if failed == 0:

        print(
            "ALL TRAJECTORY VALIDATOR TESTS PASSED!"
        )

    else:

        print(
            "SOME TRAJECTORY VALIDATOR TESTS FAILED."
        )

        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
