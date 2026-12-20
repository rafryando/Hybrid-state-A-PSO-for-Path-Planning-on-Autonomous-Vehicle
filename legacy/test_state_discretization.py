
import math

from planning.state import VehicleState
from planning.state_discretization import StateDiscretizer


def test_position_discretization():
    discretizer = StateDiscretizer()

    state = VehicleState(1.0, 2.0, 0.0)

    result = discretizer.discretize(state)

    assert result[0] == 5
    assert result[1] == 10

    print("[PASS] Position discretization")


def test_orientation_discretization():
    discretizer = StateDiscretizer()

    state = VehicleState(
        0.0,
        0.0,
        math.radians(30)
    )

    result = discretizer.discretize(state)

    assert result[2] == 14

    print("[PASS] Orientation discretization")


def test_same_cell():
    discretizer = StateDiscretizer()

    state1 = VehicleState(1.01, 2.01, 0.0)
    state2 = VehicleState(1.02, 2.02, 0.0)

    assert discretizer.same_cell(state1, state2)

    print("[PASS] Same cell detection")


def test_different_cell():
    discretizer = StateDiscretizer()

    state1 = VehicleState(1.0, 2.0, 0.0)
    state2 = VehicleState(1.5, 2.0, 0.0)

    assert not discretizer.same_cell(state1, state2)

    print("[PASS] Different cell detection")


def test_angle_wrapping():
    discretizer = StateDiscretizer()

    state1 = VehicleState(0.0, 0.0, math.pi)
    state2 = VehicleState(0.0, 0.0, -math.pi)

    assert discretizer.same_cell(state1, state2)

    print("[PASS] Angle wrapping")


if __name__ == "__main__":
    test_position_discretization()
    test_orientation_discretization()
    test_same_cell()
    test_different_cell()
    test_angle_wrapping()

    print("\nAll state discretization tests passed!")
