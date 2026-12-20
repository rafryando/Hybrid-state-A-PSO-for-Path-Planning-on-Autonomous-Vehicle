
import math

from planning.state import VehicleState
from planning.node import HybridAStarNode


def test_node_with_steering_configuration():
    state = VehicleState(
        1.0,
        2.0,
        0.0,
        steering_angles=(
            0.1,
            0.2,
            0.3,
            0.4
        )
    )

    node = HybridAStarNode(
        state=state,
        g_cost=2.0,
        h_cost=3.0
    )

    assert node.steering_angles == (
        0.1,
        0.2,
        0.3,
        0.4
    )

    assert node.has_steering_configuration

    print("[PASS] Node stores steering configuration")


def test_node_without_steering_configuration():
    state = VehicleState(1.0, 2.0, 0.0)

    node = HybridAStarNode(state)

    assert node.steering_angles is None
    assert not node.has_steering_configuration

    print("[PASS] Legacy node compatibility")


def test_total_cost():
    node = HybridAStarNode(
        state=VehicleState(0.0, 0.0, 0.0),
        g_cost=4.0,
        h_cost=6.0
    )

    assert math.isclose(node.f_cost, 10.0)

    print("[PASS] Total cost calculation")


def test_node_comparison():
    node_a = HybridAStarNode(
        VehicleState(0.0, 0.0, 0.0),
        g_cost=2.0,
        h_cost=3.0
    )

    node_b = HybridAStarNode(
        VehicleState(1.0, 1.0, 0.0),
        g_cost=4.0,
        h_cost=3.0
    )

    assert node_a < node_b
    assert not node_b < node_a

    print("[PASS] Node comparison")


def test_parent_relationship():
    parent = HybridAStarNode(
        VehicleState(
            0.0,
            0.0,
            0.0,
            steering_angles=(0.0, 0.0, 0.0, 0.0)
        ),
        g_cost=0.0,
        h_cost=5.0
    )

    child_state = VehicleState(
        1.0,
        0.0,
        0.0,
        steering_angles=(
            0.1,
            0.1,
            0.1,
            0.1
        )
    )

    child = HybridAStarNode(
        state=child_state,
        g_cost=1.0,
        h_cost=4.0,
        parent=parent
    )

    assert child.parent is parent
    assert child.parent.steering_angles == (
        0.0,
        0.0,
        0.0,
        0.0
    )

    print("[PASS] Parent relationship preserves steering history")


def test_invalid_state():
    try:
        HybridAStarNode(
            state=(1.0, 2.0, 0.0)
        )
    except TypeError:
        print("[PASS] Invalid state rejected")
        return

    raise AssertionError(
        "Invalid state should raise TypeError."
    )


def test_negative_cost():
    try:
        HybridAStarNode(
            state=VehicleState(0.0, 0.0, 0.0),
            g_cost=-1.0
        )
    except ValueError:
        print("[PASS] Negative cost rejected")
        return

    raise AssertionError(
        "Negative cost should raise ValueError."
    )


def test_non_finite_cost():
    try:
        HybridAStarNode(
            state=VehicleState(0.0, 0.0, 0.0),
            h_cost=float("inf")
        )
    except ValueError:
        print("[PASS] Non-finite cost rejected")
        return

    raise AssertionError(
        "Non-finite cost should raise ValueError."
    )


def run_tests():
    print("=" * 70)
    print("HYBRID A* NODE STEERING TEST")
    print("=" * 70)

    tests = [
        test_node_with_steering_configuration,
        test_node_without_steering_configuration,
        test_total_cost,
        test_node_comparison,
        test_parent_relationship,
        test_invalid_state,
        test_negative_cost,
        test_non_finite_cost
    ]

    passed = 0

    for test in tests:
        test()
        passed += 1

    print("-" * 70)
    print(f"Passed: {passed}/{len(tests)}")

    if passed == len(tests):
        print("ALL HYBRID A* NODE STEERING TESTS PASSED!")


if __name__ == "__main__":
    run_tests()
