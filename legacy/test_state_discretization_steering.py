
import math

from planning.state import VehicleState
from planning.state_discretization import StateDiscretizer


def create_discretizer():
    return StateDiscretizer(
        xy_resolution=0.2,
        theta_resolution=math.radians(15.0),
        steering_resolution=math.radians(10.0)
    )


def test_legacy_state_key():
    discretizer = create_discretizer()

    state = VehicleState(
        x=1.0,
        y=2.0,
        theta=0.0
    )

    key = discretizer.discretize(state)

    assert len(key) == 3

    print("[PASS] Legacy three-dimensional state key")


def test_steering_state_key():
    discretizer = create_discretizer()

    state = VehicleState(
        x=1.0,
        y=2.0,
        theta=0.0,
        steering_angles=(
            0.0,
            math.radians(10.0),
            math.radians(20.0),
            math.radians(30.0)
        )
    )

    key = discretizer.discretize(state)

    assert len(key) == 7

    print("[PASS] Seven-dimensional state key")


def test_different_steering_configuration():
    discretizer = create_discretizer()

    state_a = VehicleState(
        1.0, 2.0, 0.0,
        steering_angles=(0.0, 0.0, 0.0, 0.0)
    )

    state_b = VehicleState(
        1.0, 2.0, 0.0,
        steering_angles=(
            math.radians(20.0),
            0.0,
            0.0,
            0.0
        )
    )

    key_a = discretizer.discretize(state_a)
    key_b = discretizer.discretize(state_b)

    assert key_a != key_b

    print("[PASS] Different steering configurations produce different keys")


def test_same_steering_bin():
    discretizer = create_discretizer()

    state_a = VehicleState(
        1.0, 2.0, 0.0,
        steering_angles=(
            math.radians(1.0),
            0.0, 0.0, 0.0
        )
    )

    state_b = VehicleState(
        1.0, 2.0, 0.0,
        steering_angles=(
            math.radians(2.0),
            0.0, 0.0, 0.0
        )
    )

    assert (
        discretizer.discretize(state_a)
        == discretizer.discretize(state_b)
    )

    print("[PASS] Angles within the same steering bin share a key")


def test_different_steering_bins():
    discretizer = create_discretizer()

    state_a = VehicleState(
        1.0, 2.0, 0.0,
        steering_angles=(0.0, 0.0, 0.0, 0.0)
    )

    state_b = VehicleState(
        1.0, 2.0, 0.0,
        steering_angles=(
            math.radians(20.0),
            0.0, 0.0, 0.0
        )
    )

    assert (
        discretizer.discretize(state_a)
        != discretizer.discretize(state_b)
    )

    print("[PASS] Different steering bins produce different keys")


def test_position_discretization():
    discretizer = create_discretizer()

    state_a = VehicleState(1.01, 2.01, 0.0)
    state_b = VehicleState(1.02, 2.02, 0.0)

    assert (
        discretizer.discretize(state_a)
        == discretizer.discretize(state_b)
    )

    print("[PASS] Position discretization")


def test_orientation_wraparound():
    discretizer = create_discretizer()

    state_a = VehicleState(
        0.0, 0.0, math.pi
    )

    state_b = VehicleState(
        0.0, 0.0, -math.pi
    )

    key_a = discretizer.discretize(state_a)
    key_b = discretizer.discretize(state_b)

    assert key_a[2] == key_b[2]

    print("[PASS] Cyclic orientation discretization")


def test_steering_is_not_cyclic():
    discretizer = create_discretizer()

    state_a = VehicleState(
        0.0, 0.0, 0.0,
        steering_angles=(
            math.radians(90.0), 0.0, 0.0, 0.0
        )
    )

    state_b = VehicleState(
        0.0, 0.0, 0.0,
        steering_angles=(
            math.radians(-90.0), 0.0, 0.0, 0.0
        )
    )

    assert (
        discretizer.discretize(state_a)
        != discretizer.discretize(state_b)
    )

    print("[PASS] Mechanical steering angles are not cyclic")


def run_tests():
    print("=" * 70)
    print("STATE DISCRETIZATION STEERING TEST")
    print("=" * 70)

    tests = [
        test_legacy_state_key,
        test_steering_state_key,
        test_different_steering_configuration,
        test_same_steering_bin,
        test_different_steering_bins,
        test_position_discretization,
        test_orientation_wraparound,
        test_steering_is_not_cyclic
    ]

    passed = 0

    for test in tests:
        test()
        passed += 1

    print("-" * 70)
    print(f"Passed: {passed}/{len(tests)}")

    if passed == len(tests):
        print("ALL STATE DISCRETIZATION STEERING TESTS PASSED!")


if __name__ == "__main__":
    run_tests()
