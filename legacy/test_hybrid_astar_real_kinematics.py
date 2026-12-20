
import math

import config

from vehicle.vehicle_model import VehicleModel

from planning.state import VehicleState
from planning.motion_primitives import MotionPrimitiveGenerator
from planning.motion_primitive_validator import MotionPrimitiveValidator
from planning.motion_primitive_transition_validator import (
    MotionPrimitiveTransitionValidator
)
from planning.motion_primitive_sequence_validator import (
    MotionPrimitiveSequenceValidator
)
from planning.hybrid_astar import HybridAStar


# ============================================================
# TEST CONFIGURATION
# ============================================================

INITIAL_STEERING_ANGLES = {
    "FL": 0.0,
    "FR": 0.0,
    "RL": 0.0,
    "RR": 0.0
}

TEST_TRANSITION_TIME = 4.0


# ============================================================
# VALIDATOR FACTORY
# ============================================================

def create_sequence_validator(
    max_translational_speed=None,
    max_yaw_rate=None
):
    """
    Create the actual vehicle and motion validation pipeline.

    No mock objects are used.
    """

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

    sequence_validator = MotionPrimitiveSequenceValidator(
        primitive_validator=primitive_validator,
        transition_validator=transition_validator
    )

    return sequence_validator


def find_primitive(generator, direction):
    """Return a primitive matching the requested direction."""

    for primitive in generator.primitives:
        if primitive.direction == direction:
            return primitive

    raise ValueError(
        f"Primitive with direction '{direction}' was not found."
    )


# ============================================================
# TEST 1
# ACTUAL VEHICLE KINEMATIC VALIDATION
# ============================================================

def test_actual_primitive_family():

    generator = MotionPrimitiveGenerator()

    validator = create_sequence_validator()

    results = []

    for primitive in generator.primitives:

        result = validator.validate_sequence(
            primitives=[primitive],
            initial_steering_angles=dict(
                INITIAL_STEERING_ANGLES
            ),
            transition_time=TEST_TRANSITION_TIME,
            vehicle_stopped=True
        )

        results.append(
            (primitive, result)
        )

        assert result["feasible"], (
            f"Primitive '{primitive.name}' is infeasible. "
            f"Violations: {result['violations']}"
        )

        assert (
            result["validated_primitive_count"] == 1
        )

        assert (
            result["validated_transition_count"] == 1
        )

        print(
            f"[PASS] {primitive.name}: "
            "kinematic and steering validation"
        )

    # Default set: forward, reverse, crab_left, zero_turn_ccw,
    # zero_turn_cw, crab_right.
    assert len(results) == 6

    print(
        "[PASS] All six actual motion primitives validated"
    )


# ============================================================
# TEST 2
# REAL STEERING TRANSITION BETWEEN PRIMITIVES
# ============================================================

def test_real_steering_transition_sequence():

    generator = MotionPrimitiveGenerator()

    validator = create_sequence_validator()

    forward = find_primitive(
        generator,
        "forward"
    )

    crab_left = find_primitive(
        generator,
        "crab_left"
    )

    result = validator.validate_sequence(
        primitives=[
            forward,
            crab_left
        ],
        initial_steering_angles=dict(
            INITIAL_STEERING_ANGLES
        ),
        transition_time=TEST_TRANSITION_TIME,
        vehicle_stopped=True
    )

    assert result["feasible"], (
        "Forward-to-crab-left sequence is infeasible: "
        f"{result['violations']}"
    )

    assert result["validated_primitive_count"] == 2

    assert result["validated_transition_count"] == 2

    final_angles = result["final_steering_angles"]

    assert set(final_angles.keys()) == {
        "FL", "FR", "RL", "RR"
    }

    for angle in final_angles.values():
        assert math.isfinite(angle)

    print(
        "[PASS] Forward-to-crab-left steering transition"
    )

    print(
        "[INFO] Final steering configuration:",
        final_angles
    )


# ============================================================
# TEST 3
# INSUFFICIENT STEERING TRANSITION TIME
# ============================================================

def test_insufficient_steering_transition_rejected():

    generator = MotionPrimitiveGenerator()

    validator = create_sequence_validator()

    crab_left = find_primitive(
        generator,
        "crab_left"
    )

    result = validator.validate_sequence(
        primitives=[crab_left],
        initial_steering_angles=dict(
            INITIAL_STEERING_ANGLES
        ),
        transition_time=0.1,
        vehicle_stopped=True
    )

    assert not result["feasible"]

    assert result["failed_index"] == 0

    assert len(result["transition_results"]) == 1

    transition_result = result["transition_results"][0]

    assert not transition_result["feasible"]

    assert (
        transition_result["minimum_required_time"] > 0.1
    )

    print(
        "[PASS] Insufficient steering transition time rejected"
    )

    print(
        "[INFO] Minimum required transition time:",
        f"{transition_result['minimum_required_time']:.4f} s"
    )


# ============================================================
# TEST 4
# TRANSLATIONAL SPEED VIOLATION
# ============================================================

def test_actual_overspeed_primitive_rejected():

    generator = MotionPrimitiveGenerator(
        speed=0.75
    )

    validator = create_sequence_validator(
        max_translational_speed=0.50
    )

    forward = find_primitive(
        generator,
        "forward"
    )

    result = validator.validate_sequence(
        primitives=[forward],
        initial_steering_angles=dict(
            INITIAL_STEERING_ANGLES
        ),
        transition_time=TEST_TRANSITION_TIME,
        vehicle_stopped=True
    )

    assert not result["feasible"]

    assert len(result["primitive_results"]) == 1

    primitive_result = result["primitive_results"][0]

    assert not primitive_result["feasible"]

    assert (
        "translational_speed"
        in primitive_result["violations"]
    )

    assert (
        primitive_result["translational_speed"]
        > 0.50
    )

    print(
        "[PASS] Actual primitive validator rejects overspeed"
    )


# ============================================================
# TEST 5
# HYBRID A* WITH ACTUAL KINEMATIC VALIDATION
# ============================================================

def test_hybrid_astar_real_kinematic_search():

    generator = MotionPrimitiveGenerator()

    sequence_validator = create_sequence_validator()

    start = VehicleState(
        x=0.0,
        y=0.0,
        theta=0.0,
        steering_angles=(
            0.0,
            0.0,
            0.0,
            0.0
        )
    )

    # Generate an actual forward successor to define
    # a reachable goal for this integration test.

    successors = generator.generate_all_successors(
        start
    )

    forward_successor = next(
        successor
        for successor, primitive in successors
        if primitive.direction == "forward"
    )

    goal = VehicleState(
        x=forward_successor.x,
        y=forward_successor.y,
        theta=forward_successor.theta
    )

    planner = HybridAStar(
        motion_generator=generator,
        goal_position_tolerance=1e-6,
        goal_orientation_tolerance=1e-6,
        max_iterations=100,
        collision_checker=None,
        sequence_validator=sequence_validator,
        steering_transition_time=TEST_TRANSITION_TIME,
        enable_steering_validation=True
    )

    path = planner.search(
        start=start,
        goal=goal
    )

    assert path is not None, (
        "Hybrid A* failed to find the reachable forward goal."
    )

    assert len(path) >= 2

    # Every state in the returned path must retain
    # its validated steering configuration.

    for index, node in enumerate(path):

        assert node.state.has_steering_configuration, (
            f"Node {index} has no steering configuration."
        )

        steering = node.state.steering_dict

        assert set(steering.keys()) == {
            "FL", "FR", "RL", "RR"
        }

        for angle in steering.values():
            assert math.isfinite(angle)

    assert (
        path[-1].state.distance_to(goal)
        <= planner.goal_position_tolerance
    )

    assert (
        path[-1].state.orientation_difference(goal)
        <= planner.goal_orientation_tolerance
    )

    statistics = planner.get_statistics()

    assert statistics["expanded_nodes"] > 0

    print(
        "[PASS] Hybrid A* search with actual vehicle model"
    )

    print(
        "[PASS] Steering configuration propagated "
        "through the returned path"
    )

    print(
        "[INFO] Path nodes:",
        len(path)
    )

    print(
        "[INFO] Search statistics:",
        statistics
    )


# ============================================================
# TEST 6
# HYBRID A* REJECTS KINEMATICALLY INFEASIBLE MOTION
# ============================================================

def test_hybrid_astar_rejects_overspeed_motion():

    generator = MotionPrimitiveGenerator(
        speed=0.75
    )

    sequence_validator = create_sequence_validator(
        max_translational_speed=0.50
    )

    start = VehicleState(
        x=0.0,
        y=0.0,
        theta=0.0,
        steering_angles=(
            0.0,
            0.0,
            0.0,
            0.0
        )
    )

    # The goal requires translational motion.
    # All translational primitives exceed the configured
    # maximum speed. Zero-turn candidates cannot reach it.

    goal = VehicleState(
        x=2.0,
        y=0.0,
        theta=0.0
    )

    planner = HybridAStar(
        motion_generator=generator,
        goal_position_tolerance=0.05,
        goal_orientation_tolerance=math.radians(5.0),
        max_iterations=40,
        collision_checker=None,
        sequence_validator=sequence_validator,
        steering_transition_time=TEST_TRANSITION_TIME,
        enable_steering_validation=True
    )

    path = planner.search(
        start=start,
        goal=goal
    )

    statistics = planner.get_statistics()

    assert path is None, (
        "Planner unexpectedly found a path using "
        "kinematically infeasible translational primitives."
    )

    assert statistics["kinematic_rejections"] > 0

    print(
        "[PASS] Hybrid A* rejected kinematically "
        "infeasible translational successors"
    )

    print(
        "[INFO] Rejected kinematic successors:",
        statistics["kinematic_rejections"]
    )


# ============================================================
# TEST RUNNER
# ============================================================

def run_tests():

    tests = [
        (
            "Actual primitive family validation",
            test_actual_primitive_family
        ),
        (
            "Real steering transition sequence",
            test_real_steering_transition_sequence
        ),
        (
            "Insufficient steering transition rejection",
            test_insufficient_steering_transition_rejected
        ),
        (
            "Actual overspeed primitive rejection",
            test_actual_overspeed_primitive_rejected
        ),
        (
            "Hybrid A* real kinematic search",
            test_hybrid_astar_real_kinematic_search
        ),
        (
            "Hybrid A* kinematic rejection",
            test_hybrid_astar_rejects_overspeed_motion
        )
    ]

    passed = 0
    failed = 0

    print("=" * 70)
    print("HYBRID A* REAL KINEMATIC INTEGRATION TEST")
    print("=" * 70)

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
    print("=" * 70)
    print("INTEGRATION TEST SUMMARY")
    print("=" * 70)

    print(f"Passed : {passed}/{len(tests)}")
    print(f"Failed : {failed}/{len(tests)}")

    if failed == 0:

        print(
            "ALL REAL KINEMATIC INTEGRATION TESTS PASSED!"
        )

    else:

        print(
            "SOME INTEGRATION TESTS FAILED. "
            "CHECK THE ERROR MESSAGES ABOVE."
        )

        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
