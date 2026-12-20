
import math

from planning.state import VehicleState


def test_backward_compatibility():
    state = VehicleState(1.0, 2.0, 0.0)

    assert state.x == 1.0
    assert state.y == 2.0
    assert state.theta == 0.0
    assert state.steering_angles is None
    assert not state.has_steering_configuration

    print("[PASS] Backward compatibility")


def test_steering_configuration():
    angles = (0.1, -0.1, 0.2, -0.2)

    state = VehicleState(
        1.0,
        2.0,
        0.0,
        steering_angles=angles
    )

    assert state.steering_angles == angles
    assert state.has_steering_configuration

    print("[PASS] Four-wheel steering configuration")


def test_steering_dictionary():
    state = VehicleState(
        1.0,
        2.0,
        0.0,
        steering_angles=(0.1, 0.2, 0.3, 0.4)
    )

    expected = {
        "FL": 0.1,
        "FR": 0.2,
        "RL": 0.3,
        "RR": 0.4
    }

    assert state.steering_dict == expected

    print("[PASS] Steering dictionary conversion")


def test_heading_normalization():
    state = VehicleState(
        1.0,
        2.0,
        3.0 * math.pi
    )

    assert math.isclose(
        state.theta,
        -math.pi,
        abs_tol=1e-9
    )

    print("[PASS] Heading normalization")


def test_pose_distance():
    state_a = VehicleState(0.0, 0.0, 0.0)
    state_b = VehicleState(3.0, 4.0, 0.0)

    assert math.isclose(
        state_a.distance_to(state_b),
        5.0,
        abs_tol=1e-9
    )

    print("[PASS] Euclidean distance")


def test_orientation_difference():
    state_a = VehicleState(
        0.0,
        0.0,
        math.radians(170)
    )

    state_b = VehicleState(
        0.0,
        0.0,
        math.radians(-170)
    )

    difference = state_a.orientation_difference(state_b)

    assert math.isclose(
        difference,
        math.radians(20),
        abs_tol=1e-9
    )

    print("[PASS] Orientation difference")


def test_steering_configuration_update():
    original = VehicleState(
        1.0,
        2.0,
        0.0,
        steering_angles=(0.0, 0.0, 0.0, 0.0)
    )

    updated = original.with_steering_angles(
        (0.1, 0.2, 0.3, 0.4)
    )

    assert original.steering_angles == (
        0.0, 0.0, 0.0, 0.0
    )

    assert updated.steering_angles == (
        0.1, 0.2, 0.3, 0.4
    )

    assert original is not updated

    print("[PASS] Immutable steering configuration update")


def test_invalid_steering_length():
    try:
        VehicleState(
            0.0,
            0.0,
            0.0,
            steering_angles=(0.0, 0.0, 0.0)
        )
    except ValueError:
        print("[PASS] Invalid steering configuration length")
        return

    raise AssertionError(
        "Invalid steering configuration should raise ValueError."
    )


def test_non_finite_steering_angle():
    try:
        VehicleState(
            0.0,
            0.0,
            0.0,
            steering_angles=(0.0, 0.0, float("nan"), 0.0)
        )
    except ValueError:
        print("[PASS] Non-finite steering angle rejected")
        return

    raise AssertionError(
        "Non-finite steering angle should raise ValueError."
    )


def run_tests():
    print("=" * 65)
    print("VEHICLE STATE STEERING TEST")
    print("=" * 65)

    tests = [
        test_backward_compatibility,
        test_steering_configuration,
        test_steering_dictionary,
        test_heading_normalization,
        test_pose_distance,
        test_orientation_difference,
        test_steering_configuration_update,
        test_invalid_steering_length,
        test_non_finite_steering_angle
    ]

    passed = 0

    for test in tests:
        test()
        passed += 1

    print("-" * 65)
    print(f"Passed: {passed}/{len(tests)}")

    if passed == len(tests):
        print("ALL VEHICLE STATE TESTS PASSED!")


if __name__ == "__main__":
    run_tests()
