
from planning.state import VehicleState
from planning.node import HybridAStarNode
from planning.motion_primitives import MotionPrimitive


def test_node_initialization():
    state = VehicleState(1.0, 2.0, 0.0)

    node = HybridAStarNode(state=state)

    assert node.g_cost == 0.0
    assert node.h_cost == 0.0
    assert node.parent is None

    print("[PASS] Node initialization")


def test_f_cost():
    state = VehicleState(1.0, 2.0, 0.0)

    node = HybridAStarNode(
        state=state,
        g_cost=10.0,
        h_cost=5.0
    )

    assert node.f_cost == 15.0

    print("[PASS] F-cost calculation")


def test_parent_relationship():
    start = HybridAStarNode(
        state=VehicleState(0.0, 0.0, 0.0)
    )

    child = HybridAStarNode(
        state=VehicleState(1.0, 0.0, 0.0),
        parent=start
    )

    assert child.parent is start

    print("[PASS] Parent relationship")


def test_primitive_assignment():
    primitive = MotionPrimitive(
        name="forward",
        direction="forward",
        speed=0.5,
        duration=1.0
    )

    node = HybridAStarNode(
        state=VehicleState(1.0, 0.0, 0.0),
        primitive=primitive
    )

    assert node.primitive.name == "forward"

    print("[PASS] Motion primitive assignment")


def test_node_comparison():
    node_a = HybridAStarNode(
        state=VehicleState(0.0, 0.0, 0.0),
        g_cost=5.0,
        h_cost=5.0
    )

    node_b = HybridAStarNode(
        state=VehicleState(1.0, 0.0, 0.0),
        g_cost=3.0,
        h_cost=4.0
    )

    assert node_b < node_a

    print("[PASS] Node comparison")


if __name__ == "__main__":
    test_node_initialization()
    test_f_cost()
    test_parent_relationship()
    test_primitive_assignment()
    test_node_comparison()

    print("\nAll Hybrid A* node tests passed!")
