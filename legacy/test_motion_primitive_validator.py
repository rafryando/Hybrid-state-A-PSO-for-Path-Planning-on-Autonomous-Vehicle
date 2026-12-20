
import math

from vehicle.vehicle_model import VehicleModel
from planning.motion_primitives import MotionPrimitiveGenerator
from planning.motion_primitive_validator import (
    MotionPrimitiveValidator
)

import config


def create_validator(
    max_translational_speed=None,
    max_yaw_rate=None
):

    vehicle = VehicleModel(
        wheelbase=config.SIM_WHEELBASE,
        track_width=config.SIM_TRACK_WIDTH,
        wheel_radius=config.SIM_WHEEL_RADIUS,
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        max_wheel_angular_speed=config.SIM_MAX_WHEEL_SPEED
    )

    validator = MotionPrimitiveValidator(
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

    return validator


def test_forward():

    generator = MotionPrimitiveGenerator()

    validator = create_validator()

    primitive = next(
        p for p in generator.primitives
        if p.name == "forward"
    )

    result = validator.validate(primitive)

    assert result["feasible"]

    print("[PASS] Forward primitive validation")


def test_reverse():

    generator = MotionPrimitiveGenerator()

    validator = create_validator()

    primitive = next(
        p for p in generator.primitives
        if p.name == "reverse"
    )

    result = validator.validate(primitive)

    assert result["feasible"]

    print("[PASS] Reverse primitive validation")


def test_crab_left():

    generator = MotionPrimitiveGenerator()

    validator = create_validator()

    primitive = next(
        p for p in generator.primitives
        if p.name == "crab_left"
    )

    result = validator.validate(primitive)

    assert result["feasible"]

    print("[PASS] Crab-left primitive validation")


def test_zero_turn_ccw():

    generator = MotionPrimitiveGenerator()

    validator = create_validator()

    primitive = next(
        p for p in generator.primitives
        if p.name == "zero_turn_ccw"
    )

    result = validator.validate(primitive)

    assert result["feasible"]

    print("[PASS] Zero-turn CCW validation")


def test_zero_turn_cw():

    generator = MotionPrimitiveGenerator()

    validator = create_validator()

    primitive = next(
        p for p in generator.primitives
        if p.name == "zero_turn_cw"
    )

    result = validator.validate(primitive)

    assert result["feasible"]

    print("[PASS] Zero-turn CW validation")


def test_translational_speed_violation():

    generator = MotionPrimitiveGenerator(
        speed=0.5
    )

    validator = create_validator(
        max_translational_speed=0.2
    )

    primitive = next(
        p for p in generator.primitives
        if p.name == "forward"
    )

    result = validator.validate(primitive)

    assert not result["feasible"]

    assert (
        "translational_speed"
        in result["violations"]
    )

    print("[PASS] Translational speed violation detected")


def test_yaw_rate_violation():

    generator = MotionPrimitiveGenerator(
        rotation_rate=math.radians(30)
    )

    validator = create_validator(
        max_yaw_rate=math.radians(10)
    )

    primitive = next(
        p for p in generator.primitives
        if p.name == "zero_turn_ccw"
    )

    result = validator.validate(primitive)

    assert not result["feasible"]

    assert "yaw_rate" in result["violations"]

    print("[PASS] Yaw rate violation detected")


def test_all_primitives():

    generator = MotionPrimitiveGenerator()

    validator = create_validator()

    results = validator.validate_all(
        generator.primitives
    )

    assert len(results) == 6

    assert all(
        result["feasible"]
        for result in results
    )

    print("[PASS] All primitive validation")


if __name__ == "__main__":

    print("=" * 65)
    print("MOTION PRIMITIVE VALIDATOR TEST")
    print("=" * 65)

    tests = [
        test_forward,
        test_reverse,
        test_crab_left,
        test_zero_turn_ccw,
        test_zero_turn_cw,
        test_translational_speed_violation,
        test_yaw_rate_violation,
        test_all_primitives
    ]

    passed = 0

    for test in tests:

        test()
        passed += 1

    print("-" * 65)
    print(f"Passed: {passed}/{len(tests)}")
    print("ALL MOTION PRIMITIVE VALIDATOR TESTS PASSED!")
