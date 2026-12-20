
import math

from planning.motion_primitive_transition_validator import (
    MotionPrimitiveTransitionValidator
)


def create_validator():
    return MotionPrimitiveTransitionValidator(
        max_steering_angle=math.radians(90),
        max_steering_rate=math.radians(60),
        require_vehicle_stopped=True
    )


def make_angles(fl, fr, rl, rr):
    return {
        "FL": fl,
        "FR": fr,
        "RL": rl,
        "RR": rr
    }


def test_zero_angle_change():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = make_angles(0.0, 0.0, 0.0, 0.0)

    result = validator.validate(
        previous, target, transition_time=0.1
    )

    assert result["feasible"]
    assert result["minimum_required_time"] == 0.0

    print("[PASS] Zero steering angle change")


def test_valid_transition():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = make_angles(
        math.radians(30),
        math.radians(30),
        math.radians(30),
        math.radians(30)
    )

    result = validator.validate(
        previous, target, transition_time=0.6
    )

    assert result["feasible"]
    assert math.isclose(
        result["minimum_required_time"], 0.5
    )

    print("[PASS] Valid steering transition")


def test_insufficient_transition_time():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = make_angles(
        math.radians(30),
        math.radians(30),
        math.radians(30),
        math.radians(30)
    )

    result = validator.validate(
        previous, target, transition_time=0.3
    )

    assert not result["feasible"]
    assert any(
        "steering rate limit" in item
        for item in result["violations"]
    )

    print("[PASS] Insufficient transition time detected")


def test_worst_wheel_determines_transition_time():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = make_angles(
        math.radians(10),
        math.radians(20),
        math.radians(30),
        math.radians(60)
    )

    result = validator.validate(
        previous, target, transition_time=1.0
    )

    assert result["feasible"]
    assert math.isclose(
        result["minimum_required_time"], 1.0
    )

    print("[PASS] Maximum wheel transition time")


def test_steering_angle_limit():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = make_angles(
        math.radians(100), 0.0, 0.0, 0.0
    )

    result = validator.validate(
        previous, target, transition_time=2.0
    )

    assert not result["feasible"]
    assert any(
        "steering angle limit" in item
        for item in result["violations"]
    )

    print("[PASS] Steering angle limit detected")


def test_vehicle_must_be_stopped():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = make_angles(
        math.radians(20),
        math.radians(20),
        math.radians(20),
        math.radians(20)
    )

    result = validator.validate(
        previous,
        target,
        transition_time=0.5,
        vehicle_stopped=False
    )

    assert not result["feasible"]
    assert not result["stationary_valid"]

    print("[PASS] Moving vehicle transition rejected")


def test_missing_wheel():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = {
        "FL": 0.0,
        "FR": 0.0,
        "RL": 0.0
    }

    try:
        validator.validate(
            previous, target, transition_time=0.5
        )
    except ValueError:
        print("[PASS] Missing wheel detected")
    else:
        raise AssertionError("Missing wheel was not detected")


def test_invalid_transition_time():
    validator = create_validator()

    previous = make_angles(0.0, 0.0, 0.0, 0.0)
    target = make_angles(0.0, 0.0, 0.0, 0.0)

    try:
        validator.validate(
            previous, target, transition_time=0.0
        )
    except ValueError:
        print("[PASS] Invalid transition time rejected")
    else:
        raise AssertionError("Invalid transition time accepted")


def run_all_tests():
    print("=" * 65)
    print("MOTION PRIMITIVE TRANSITION VALIDATOR TEST")
    print("=" * 65)

    tests = [
        test_zero_angle_change,
        test_valid_transition,
        test_insufficient_transition_time,
        test_worst_wheel_determines_transition_time,
        test_steering_angle_limit,
        test_vehicle_must_be_stopped,
        test_missing_wheel,
        test_invalid_transition_time
    ]

    passed = 0

    for test in tests:
        test()
        passed += 1

    print("-" * 65)
    print(f"Passed: {passed}/{len(tests)}")
    print("ALL TRANSITION VALIDATOR TESTS PASSED!")


if __name__ == "__main__":
    run_all_tests()
