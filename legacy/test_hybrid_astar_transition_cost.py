
import math

from planning.hybrid_astar import HybridAStar
from planning.motion_primitives import MotionPrimitiveGenerator


def create_planner(rotation_cost_radius=0.5):

    return HybridAStar(
        motion_generator=MotionPrimitiveGenerator(
            speed=0.5,
            duration=1.0,
            rotation_rate=math.radians(30)
        ),
        rotation_cost_radius=rotation_cost_radius
    )


def test_forward_cost():

    planner = create_planner()

    primitive = next(
        p for p in planner.motion_generator.primitives
        if p.name == "forward"
    )

    cost = planner.calculate_transition_cost(primitive)

    assert math.isclose(cost, 0.5)

    print("[PASS] Forward transition cost")


def test_reverse_cost():

    planner = create_planner()

    primitive = next(
        p for p in planner.motion_generator.primitives
        if p.name == "reverse"
    )

    cost = planner.calculate_transition_cost(primitive)

    assert math.isclose(cost, 0.5)

    print("[PASS] Reverse transition cost")


def test_crab_left_cost():

    planner = create_planner()

    primitive = next(
        p for p in planner.motion_generator.primitives
        if p.name == "crab_left"
    )

    cost = planner.calculate_transition_cost(primitive)

    assert math.isclose(cost, 0.5)

    print("[PASS] Crab-left transition cost")


def test_zero_turn_ccw_cost():

    planner = create_planner()

    primitive = next(
        p for p in planner.motion_generator.primitives
        if p.name == "zero_turn_ccw"
    )

    expected = (
        0.5 * math.radians(30) * 1.0
    )

    cost = planner.calculate_transition_cost(primitive)

    assert math.isclose(cost, expected)

    print("[PASS] Zero-turn CCW transition cost")


def test_zero_turn_cw_cost():

    planner = create_planner()

    primitive = next(
        p for p in planner.motion_generator.primitives
        if p.name == "zero_turn_cw"
    )

    cost = planner.calculate_transition_cost(primitive)

    assert cost > 0

    print("[PASS] Zero-turn CW transition cost")


def test_zero_turn_positive_cost():

    planner = create_planner()

    zero_turns = [
        p for p in planner.motion_generator.primitives
        if "zero_turn" in p.name
    ]

    for primitive in zero_turns:

        cost = planner.calculate_transition_cost(primitive)

        assert cost > 0

    print("[PASS] Zero-turn always has positive cost")


def test_rotation_radius_effect():

    planner_small = create_planner(0.5)
    planner_large = create_planner(1.0)

    primitive_small = next(
        p for p in planner_small.motion_generator.primitives
        if p.name == "zero_turn_ccw"
    )

    primitive_large = next(
        p for p in planner_large.motion_generator.primitives
        if p.name == "zero_turn_ccw"
    )

    cost_small = planner_small.calculate_transition_cost(
        primitive_small
    )

    cost_large = planner_large.calculate_transition_cost(
        primitive_large
    )

    assert cost_large > cost_small

    print("[PASS] Rotation radius affects cost")


def test_invalid_rotation_radius():

    try:
        create_planner(0.0)

    except ValueError:
        print("[PASS] Invalid rotation radius rejected")
        return

    raise AssertionError(
        "Invalid rotation radius was accepted."
    )


def test_motion_cost_factors_scale_translation():

    planner = HybridAStar(
        motion_generator=MotionPrimitiveGenerator(
            speed=0.5,
            duration=1.0,
            rotation_rate=math.radians(30),
            diagonal_angles=(math.radians(30),)
        ),
        motion_cost_factors={
            "crab_left": 2.0,
            "crab_right": 2.0,
            "diagonal_left": 1.3,
            "diagonal_right": 1.3,
        }
    )

    costs = {
        p.name: planner.calculate_transition_cost(p)
        for p in planner.motion_generator.primitives
    }

    assert math.isclose(costs["forward"], 0.5)
    assert math.isclose(costs["reverse"], 0.5)
    assert math.isclose(costs["crab_left"], 1.0)
    assert math.isclose(costs["crab_right"], 1.0)
    assert math.isclose(costs["diagonal_left_30"], 0.65)
    assert math.isclose(costs["diagonal_right_30"], 0.65)

    # Zero-turn has no translation, so factors do not apply.
    assert math.isclose(
        costs["zero_turn_ccw"], 0.5 * math.radians(30) * 1.0
    )

    print("[PASS] Motion cost factors scale translational cost")


def test_invalid_motion_cost_factors():

    for factors in ({"crab_left": 0.5}, {"crab_left": math.inf},
                    {"crab_left": True}, {3: 2.0}):

        try:
            HybridAStar(motion_cost_factors=factors)
        except ValueError:
            continue

        raise AssertionError(f"Invalid factors accepted: {factors}")

    print("[PASS] Invalid motion cost factors rejected")


if __name__ == "__main__":

    print("=" * 65)
    print("HYBRID A* TRANSITION COST TEST")
    print("=" * 65)

    tests = [
        test_forward_cost,
        test_reverse_cost,
        test_crab_left_cost,
        test_zero_turn_ccw_cost,
        test_zero_turn_cw_cost,
        test_zero_turn_positive_cost,
        test_rotation_radius_effect,
        test_invalid_rotation_radius,
        test_motion_cost_factors_scale_translation,
        test_invalid_motion_cost_factors
    ]

    for test in tests:
        test()

    print("-" * 65)
    print(f"Passed: {len(tests)}/{len(tests)}")
    print("ALL TRANSITION COST TESTS PASSED!")
