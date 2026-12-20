
import math

from planning.state import VehicleState
from planning.hybrid_astar import HybridAStar


def test_start_equals_goal():
    planner = HybridAStar()

    start = VehicleState(0.0, 0.0, 0.0)
    goal = VehicleState(0.0, 0.0, 0.0)

    path = planner.search(start, goal)

    assert path is not None
    assert len(path) == 1

    print("[PASS] Start equals goal")


def test_simple_forward_path():
    planner = HybridAStar()

    start = VehicleState(0.0, 0.0, 0.0)
    goal = VehicleState(1.0, 0.0, 0.0)

    path = planner.search(start, goal)

    assert path is not None
    assert math.isclose(path[-1].state.x, 1.0, abs_tol=1e-9)
    assert math.isclose(path[-1].state.y, 0.0, abs_tol=1e-9)

    print("[PASS] Simple forward path")


def test_crab_left_path():
    planner = HybridAStar()

    start = VehicleState(0.0, 0.0, 0.0)
    goal = VehicleState(0.0, 1.0, 0.0)

    path = planner.search(start, goal)

    assert path is not None
    assert math.isclose(path[-1].state.y, 1.0, abs_tol=1e-9)

    assert any(
        node.primitive is not None
        and node.primitive.direction == "crab_left"
        for node in path
    )

    print("[PASS] Crab-left path")


def test_diagonal_path():
    planner = HybridAStar()

    start = VehicleState(0.0, 0.0, 0.0)
    goal = VehicleState(1.0, 1.0, 0.0)

    path = planner.search(start, goal)

    assert path is not None

    assert math.isclose(
        path[-1].state.x, 1.0, abs_tol=1e-9
    )

    assert math.isclose(
        path[-1].state.y, 1.0, abs_tol=1e-9
    )

    print("[PASS] Diagonal path")


def test_path_reconstruction():
    planner = HybridAStar()

    start = VehicleState(0.0, 0.0, 0.0)
    goal = VehicleState(1.0, 0.5, 0.0)

    path = planner.search(start, goal)

    assert path is not None
    assert path[0].parent is None
    assert path[-1].state.distance_to(goal) <= (
        planner.goal_position_tolerance
    )

    print("[PASS] Path reconstruction")


if __name__ == "__main__":
    test_start_equals_goal()
    test_simple_forward_path()
    test_crab_left_path()
    test_diagonal_path()
    test_path_reconstruction()

    print("\nAll Hybrid A* search tests passed!")
