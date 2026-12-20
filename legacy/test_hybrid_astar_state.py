
import math

from planning.state import VehicleState, normalize_angle


def test_angle_normalization():
    angle = normalize_angle(3.0 * math.pi)

    assert math.isclose(angle, -math.pi, abs_tol=1e-9)
    print("[PASS] Angle normalization")


def test_state_initialization():
    state = VehicleState(2.0, 3.0, 0.0)

    assert state.x == 2.0
    assert state.y == 3.0
    assert state.theta == 0.0

    print("[PASS] State initialization")


def test_angle_overflow():
    state = VehicleState(0.0, 0.0, 5.0 * math.pi)

    assert math.isclose(
        state.theta,
        -math.pi,
        abs_tol=1e-9
    )

    print("[PASS] Angle overflow handling")


def test_distance():
    state1 = VehicleState(0.0, 0.0, 0.0)
    state2 = VehicleState(3.0, 4.0, 0.0)

    assert math.isclose(
        state1.distance_to(state2),
        5.0,
        abs_tol=1e-9
    )

    print("[PASS] Euclidean distance")


def test_orientation_difference():
    state1 = VehicleState(0.0, 0.0, math.radians(170))
    state2 = VehicleState(0.0, 0.0, math.radians(-170))

    difference = state1.orientation_difference(state2)

    assert math.isclose(
        difference,
        math.radians(20),
        abs_tol=1e-9
    )

    print("[PASS] Orientation difference")


if __name__ == "__main__":
    test_angle_normalization()
    test_state_initialization()
    test_angle_overflow()
    test_distance()
    test_orientation_difference()

    print("\nAll Hybrid A* state tests passed!")
