
import math

import config

from vehicle.vehicle_model import VehicleModel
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


def create_sequence_validator():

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
        max_yaw_rate=config.SIM_MAX_YAW_RATE,
        max_translational_speed=config.SIM_MAX_TRANSLATIONAL_SPEED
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


def create_primitives():

    generator = MotionPrimitiveGenerator(
        speed=config.SIM_MAX_TRANSLATIONAL_SPEED,
        duration=1.0,
        rotation_rate=config.SIM_MAX_YAW_RATE
    )

    primitives = generator.generate_all_successors

    # Ambil primitive tanpa perlu menentukan state kendaraan.
    return generator._create_primitives()


def create_initial_angles():

    return {
        "FL": 0.0,
        "FR": 0.0,
        "RL": 0.0,
        "RR": 0.0
    }


def test_complete_sequence():

    validator = create_sequence_validator()
    primitives = create_primitives()

    result = validator.validate_sequence(
        primitives=primitives,
        initial_steering_angles=create_initial_angles(),
        transition_time=3.0
    )

    assert result["feasible"], result["violations"]
    assert result["primitive_count"] == 6
    assert result["validated_primitive_count"] == 6
    assert result["validated_transition_count"] == 6
    assert result["failed_index"] is None

    print("[PASS] Complete six-primitive sequence")


def test_steering_configuration_propagation():

    validator = create_sequence_validator()
    primitives = create_primitives()

    result = validator.validate_sequence(
        primitives=primitives,
        initial_steering_angles=create_initial_angles(),
        transition_time=3.0
    )

    assert result["feasible"]

    final_angles = result["final_steering_angles"]

    assert set(final_angles.keys()) == {
        "FL", "FR", "RL", "RR"
    }

    assert all(
        math.isfinite(angle)
        for angle in final_angles.values()
    )

    print("[PASS] Steering configuration propagation")


def test_insufficient_transition_time():

    validator = create_sequence_validator()
    primitives = create_primitives()

    result = validator.validate_sequence(
        primitives=primitives,
        initial_steering_angles=create_initial_angles(),
        transition_time=0.1
    )

    assert not result["feasible"]
    assert result["failed_index"] is not None
    assert len(result["violations"]) > 0

    print("[PASS] Insufficient transition time rejected")


def test_vehicle_must_be_stopped():

    validator = create_sequence_validator()
    primitives = create_primitives()

    result = validator.validate_sequence(
        primitives=primitives,
        initial_steering_angles=create_initial_angles(),
        transition_time=3.0,
        vehicle_stopped=False
    )

    assert not result["feasible"]
    assert result["failed_index"] == 0

    print("[PASS] Moving vehicle sequence rejected")


def test_empty_sequence():

    validator = create_sequence_validator()

    try:
        validator.validate_sequence(
            primitives=[],
            initial_steering_angles=create_initial_angles(),
            transition_time=3.0
        )

    except ValueError:
        print("[PASS] Empty sequence rejected")

    else:
        raise AssertionError(
            "Empty sequence should be rejected."
        )


def test_invalid_initial_configuration():

    validator = create_sequence_validator()
    primitives = create_primitives()

    invalid_angles = {
        "FL": 0.0,
        "FR": 0.0,
        "RL": 0.0
    }

    try:
        validator.validate_sequence(
            primitives=primitives,
            initial_steering_angles=invalid_angles,
            transition_time=3.0
        )

    except ValueError:
        print("[PASS] Invalid initial steering configuration rejected")

    else:
        raise AssertionError(
            "Invalid initial steering configuration accepted."
        )


def run_all_tests():

    print("=" * 70)
    print("MOTION PRIMITIVE SEQUENCE VALIDATOR TEST")
    print("=" * 70)

    tests = [
        test_complete_sequence,
        test_steering_configuration_propagation,
        test_insufficient_transition_time,
        test_vehicle_must_be_stopped,
        test_empty_sequence,
        test_invalid_initial_configuration
    ]

    passed = 0

    for test in tests:
        test()
        passed += 1

    print("-" * 70)
    print(f"Passed: {passed}/{len(tests)}")
    print("ALL SEQUENCE VALIDATOR TESTS PASSED!")


if __name__ == "__main__":
    run_all_tests()
