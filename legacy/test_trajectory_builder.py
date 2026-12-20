
import math

import config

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
    TrajectoryBuilder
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


# ============================================================
# VALIDATOR FACTORY
# ============================================================

def create_sequence_validator():

    vehicle = VehicleModel(
        wheelbase=config.SIM_WHEELBASE,
        track_width=config.SIM_TRACK_WIDTH,
        wheel_radius=config.SIM_WHEEL_RADIUS,
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        max_wheel_angular_speed=config.SIM_MAX_WHEEL_SPEED
    )

    primitive_validator = MotionPrimitiveValidator(
        vehicle_model=vehicle,
        max_yaw_rate=config.SIM_MAX_YAW_RATE,
        max_translational_speed=(
            config.SIM_MAX_TRANSLATIONAL_SPEED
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
# FACTORY
# ============================================================

def create_generator():

    return MotionPrimitiveGenerator()


def create_builder(
    generator,
    sequence_validator,
    transition_time=TRANSITION_TIME
):

    return TrajectoryBuilder(
        motion_generator=generator,
        sequence_validator=sequence_validator,
        steering_transition_time=transition_time,
        sample_period=SAMPLE_PERIOD
    )


def find_primitive(generator, direction):

    for primitive in generator.primitives:

        if primitive.direction == direction:
            return primitive

    raise ValueError(
        f"Primitive '{direction}' not found."
    )


# ============================================================
# BUILD TEST PATH FROM REAL PRIMITIVES
# ============================================================

def create_test_path(
    directions,
    generator,
    sequence_validator,
    transition_time=TRANSITION_TIME
):
    """
    Generate a valid HybridAStarNode path by using
    the actual primitive and sequence validators.
    """

    start_state = VehicleState(
        x=1.0,
        y=1.0,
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

        result = sequence_validator.validate_sequence(
            primitives=[primitive],
            initial_steering_angles=(
                current_node.state.steering_dict
            ),
            transition_time=transition_time,
            vehicle_stopped=True
        )

        if not result["feasible"]:

            raise AssertionError(
                f"Test primitive {direction} is infeasible: "
                f"{result['violations']}"
            )

        pose = generator.generate_successor(
            current_node.state,
            primitive
        )

        final_angles = result["final_steering_angles"]

        steering_tuple = tuple(
            final_angles[wheel]
            for wheel in ("FL", "FR", "RL", "RR")
        )

        successor_state = pose.with_steering_angles(
            steering_tuple
        )

        transition_cost = (
            primitive.speed * primitive.duration
            + 0.5 * abs(
                primitive.angular_velocity
            ) * primitive.duration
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
# TEST 1
# FORWARD TRAJECTORY
# ============================================================

def test_forward_trajectory():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=["forward"],
        generator=generator,
        sequence_validator=validator
    )

    builder = create_builder(
        generator,
        validator
    )

    trajectory = builder.build(path)

    assert trajectory.sample_count == 11

    assert math.isclose(
        trajectory.motion_duration,
        1.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        trajectory.steering_transition_duration,
        0.0,
        abs_tol=1e-9
    )

    final_point = trajectory.points[-1]

    assert math.isclose(
        final_point.vx,
        0.5,
        abs_tol=1e-9
    )

    assert math.isclose(
        final_point.vy,
        0.0,
        abs_tol=1e-9
    )

    print("[PASS] Forward trajectory generation")


# ============================================================
# TEST 2
# REVERSE TRAJECTORY
# ============================================================

def test_reverse_trajectory():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=["reverse"],
        generator=generator,
        sequence_validator=validator
    )

    builder = create_builder(
        generator,
        validator
    )

    trajectory = builder.build(path)

    final_point = trajectory.points[-1]

    assert math.isclose(
        final_point.vx,
        -0.5,
        abs_tol=1e-9
    )

    assert math.isclose(
        final_point.vy,
        0.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        final_point.omega,
        0.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        trajectory.duration,
        1.0,
        abs_tol=1e-9
    )

    print("[PASS] Reverse trajectory generation")


# ============================================================
# TEST 3
# FORWARD TO CRAB-LEFT
# ============================================================

def test_forward_to_crab_left():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=[
            "forward",
            "crab_left"
        ],
        generator=generator,
        sequence_validator=validator
    )

    builder = create_builder(
        generator,
        validator
    )

    trajectory = builder.build(path)

    # Forward duration = 1.0 s.
    # Steering transition = 1.5 s.
    # Crab-left duration = 1.0 s.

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

    transition_points = [
        point
        for point in trajectory.points
        if point.phase == "steering_transition"
    ]

    assert len(transition_points) == 15

    for point in transition_points:

        assert math.isclose(
            point.vx,
            0.0,
            abs_tol=1e-9
        )

        assert math.isclose(
            point.vy,
            0.0,
            abs_tol=1e-9
        )

        assert math.isclose(
            point.omega,
            0.0,
            abs_tol=1e-9
        )

    final_point = trajectory.points[-1]

    assert math.isclose(
        final_point.vx,
        0.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        final_point.vy,
        0.5,
        abs_tol=1e-9
    )

    assert trajectory.has_velocity_discontinuities

    print("[PASS] Forward-to-crab-left trajectory")

    print(
        "[INFO] Steering transition samples:",
        len(transition_points)
    )


# ============================================================
# TEST 4
# ZERO-TURN CCW
# ============================================================

def test_zero_turn_ccw_trajectory():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=["zero_turn_ccw"],
        generator=generator,
        sequence_validator=validator
    )

    builder = create_builder(
        generator,
        validator
    )

    trajectory = builder.build(path)

    final_point = trajectory.points[-1]

    assert math.isclose(
        final_point.vx,
        0.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        final_point.vy,
        0.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        final_point.omega,
        math.radians(30.0),
        abs_tol=1e-9
    )

    assert math.isclose(
        trajectory.motion_duration,
        1.0,
        abs_tol=1e-9
    )

    print(
        "[PASS] Zero-turn CCW trajectory generation"
    )


# ============================================================
# TEST 5
# INSUFFICIENT STEERING TRANSITION TIME
# ============================================================

def test_insufficient_transition_time():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=[
            "forward",
            "crab_left"
        ],
        generator=generator,
        sequence_validator=validator,
        transition_time=TRANSITION_TIME
    )

    builder = create_builder(
        generator,
        validator,
        transition_time=0.1
    )

    try:

        builder.build(path)

    except ValueError as error:

        assert (
            "infeasible" in str(error).lower()
            or "transition" in str(error).lower()
        )

        print(
            "[PASS] Insufficient transition time rejected"
        )

        return

    raise AssertionError(
        "Trajectory builder accepted an invalid steering transition."
    )


# ============================================================
# TEST 6
# TIMESTAMP MONOTONICITY AND SAMPLE INTERVAL
# ============================================================

def test_timestamp_monotonicity():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=[
            "forward",
            "crab_left"
        ],
        generator=generator,
        sequence_validator=validator
    )

    builder = create_builder(
        generator,
        validator
    )

    trajectory = builder.build(path)

    timestamps = [
        point.t
        for point in trajectory.points
    ]

    assert timestamps[0] == 0.0

    for index in range(1, len(timestamps)):

        interval = (
            timestamps[index]
            - timestamps[index - 1]
        )

        assert interval > 0.0

        assert interval <= SAMPLE_PERIOD + 1e-9

    print(
        "[PASS] Timestamp monotonicity and sample interval"
    )


# ============================================================
# TEST 7
# OUTPUT FORMAT
# ============================================================

def test_trajectory_output_format():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=["forward"],
        generator=generator,
        sequence_validator=validator
    )

    builder = create_builder(
        generator,
        validator
    )

    trajectory = builder.build(path)

    tuples = trajectory.to_tuples()

    dictionaries = trajectory.to_dicts()

    assert len(tuples) == trajectory.sample_count

    assert len(dictionaries) == trajectory.sample_count

    for point in tuples:

        assert len(point) == 7

        assert all(
            math.isfinite(value)
            for value in point
        )

    required_fields = {
        "x",
        "y",
        "theta",
        "t",
        "vx",
        "vy",
        "omega"
    }

    for point in dictionaries:

        assert required_fields.issubset(
            point.keys()
        )

    print("[PASS] Seven-variable trajectory output format")


# ============================================================
# TEST 8
# START EQUALS GOAL
# ============================================================

def test_single_node_path():

    generator = create_generator()

    validator = create_sequence_validator()

    path = create_test_path(
        directions=[],
        generator=generator,
        sequence_validator=validator
    )

    builder = create_builder(
        generator,
        validator
    )

    trajectory = builder.build(path)

    assert trajectory.sample_count == 1

    assert math.isclose(
        trajectory.duration,
        0.0,
        abs_tol=1e-12
    )

    assert trajectory.motion_duration == 0.0

    assert trajectory.steering_transition_duration == 0.0

    print("[PASS] Single-node trajectory")


# ============================================================
# TEST RUNNER
# ============================================================

def run_tests():

    tests = [
        (
            "Forward trajectory",
            test_forward_trajectory
        ),
        (
            "Reverse trajectory",
            test_reverse_trajectory
        ),
        (
            "Forward-to-crab-left",
            test_forward_to_crab_left
        ),
        (
            "Zero-turn CCW",
            test_zero_turn_ccw_trajectory
        ),
        (
            "Insufficient transition time",
            test_insufficient_transition_time
        ),
        (
            "Timestamp monotonicity",
            test_timestamp_monotonicity
        ),
        (
            "Trajectory output format",
            test_trajectory_output_format
        ),
        (
            "Single-node path",
            test_single_node_path
        )
    ]

    passed = 0
    failed = 0

    print("=" * 72)
    print("TRAJECTORY BUILDER TEST")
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
    print("TRAJECTORY BUILDER TEST SUMMARY")
    print("=" * 72)

    print(f"Passed : {passed}/{len(tests)}")
    print(f"Failed : {failed}/{len(tests)}")

    if failed == 0:

        print(
            "ALL TRAJECTORY BUILDER TESTS PASSED!"
        )

    else:

        print(
            "SOME TRAJECTORY BUILDER TESTS FAILED."
        )

        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
