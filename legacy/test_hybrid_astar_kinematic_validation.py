
import math

from planning.state import VehicleState
from planning.motion_primitives import MotionPrimitive
from planning.hybrid_astar import HybridAStar


# =========================================================
# MOCK MOTION GENERATOR
# =========================================================

class MockMotionGenerator:
    """
    Generates one forward successor for integration testing.
    """

    def __init__(self, primitive=None):
        self.primitive = primitive or MotionPrimitive(
            name="forward",
            direction="forward",
            speed=0.5,
            duration=2.0,
            angular_velocity=0.0
        )

    def generate_all_successors(self, state):

        # Generate only one successor.
        if state.x >= 0.5:
            return []

        successor = VehicleState(
            x=1.0,
            y=state.y,
            theta=state.theta
        )

        return [
            (successor, self.primitive)
        ]


# =========================================================
# MOCK SEQUENCE VALIDATOR
# =========================================================

class MockSequenceValidator:
    """
    Simulates MotionPrimitiveSequenceValidator results.
    """

    def __init__(
        self,
        feasible=True,
        transition_feasible=True,
        final_angles=None
    ):

        self.feasible = feasible
        self.transition_feasible = transition_feasible

        self.final_angles = final_angles or {
            "FL": 0.1,
            "FR": 0.1,
            "RL": 0.1,
            "RR": 0.1
        }

    def validate_sequence(
        self,
        primitives,
        initial_steering_angles,
        transition_time,
        vehicle_stopped=True
    ):

        if not self.feasible:

            return {
                "feasible": False,
                "primitive_results": [
                    {
                        "feasible": False,
                        "violations": [
                            "Mock kinematic violation."
                        ]
                    }
                ],
                "transition_results": [],
                "final_steering_angles": dict(
                    initial_steering_angles
                )
            }

        if not self.transition_feasible:

            return {
                "feasible": False,
                "primitive_results": [
                    {
                        "feasible": True,
                        "violations": []
                    }
                ],
                "transition_results": [
                    {
                        "feasible": False,
                        "violations": [
                            "Mock steering transition violation."
                        ]
                    }
                ],
                "final_steering_angles": dict(
                    initial_steering_angles
                )
            }

        return {
            "feasible": True,
            "primitive_results": [
                {
                    "feasible": True,
                    "violations": []
                }
            ],
            "transition_results": [
                {
                    "feasible": True,
                    "violations": []
                }
            ],
            "initial_steering_angles": dict(
                initial_steering_angles
            ),
            "final_steering_angles": dict(
                self.final_angles
            ),
            "violations": []
        }


# =========================================================
# TEST UTILITIES
# =========================================================

def create_start_state(with_steering=True):

    if with_steering:

        return VehicleState(
            x=0.0,
            y=0.0,
            theta=0.0,
            steering_angles=(
                0.0,
                0.0,
                0.0,
                0.0
            )
        )

    return VehicleState(
        x=0.0,
        y=0.0,
        theta=0.0
    )


def create_goal_state():

    return VehicleState(
        x=1.0,
        y=0.0,
        theta=0.0
    )


def create_planner(
    validator,
    enable=True
):

    return HybridAStar(
        motion_generator=MockMotionGenerator(),
        sequence_validator=validator,
        steering_transition_time=1.0,
        enable_steering_validation=enable,
        goal_position_tolerance=0.01,
        goal_orientation_tolerance=math.radians(1),
        max_iterations=20
    )


# =========================================================
# TEST 1: INITIAL STEERING CONFIGURATION REQUIRED
# =========================================================

def test_initial_steering_required():

    validator = MockSequenceValidator()

    planner = create_planner(validator)

    start = create_start_state(
        with_steering=False
    )

    goal = create_goal_state()

    try:

        planner.search(start, goal)

        assert False, (
            "Expected ValueError for missing steering configuration."
        )

    except ValueError:

        print(
            "[PASS] Initial steering configuration required"
        )


# =========================================================
# TEST 2: VALID SUCCESSOR STEERING PROPAGATION
# =========================================================

def test_successor_steering_propagation():

    expected_angles = {
        "FL": 0.1,
        "FR": 0.2,
        "RL": 0.3,
        "RR": 0.4
    }

    validator = MockSequenceValidator(
        feasible=True,
        transition_feasible=True,
        final_angles=expected_angles
    )

    planner = create_planner(validator)

    start = create_start_state()
    goal = create_goal_state()

    path = planner.search(start, goal)

    assert path is not None
    assert len(path) == 2

    final_state = path[-1].state

    assert final_state.has_steering_configuration

    for wheel, expected in expected_angles.items():

        actual = final_state.steering_dict[wheel]

        assert math.isclose(
            actual,
            expected,
            abs_tol=1e-9
        )

    print(
        "[PASS] Successor steering configuration propagated"
    )


# =========================================================
# TEST 3: KINEMATICALLY INFEASIBLE SUCCESSOR REJECTED
# =========================================================

def test_kinematic_rejection():

    validator = MockSequenceValidator(
        feasible=False
    )

    planner = create_planner(validator)

    start = create_start_state()
    goal = create_goal_state()

    path = planner.search(start, goal)

    assert path is None

    statistics = planner.get_statistics()

    assert statistics["kinematic_rejections"] == 1

    assert (
        statistics["steering_transition_rejections"] == 0
    )

    print(
        "[PASS] Kinematically infeasible successor rejected"
    )


# =========================================================
# TEST 4: INVALID STEERING TRANSITION REJECTED
# =========================================================

def test_steering_transition_rejection():

    validator = MockSequenceValidator(
        feasible=True,
        transition_feasible=False
    )

    planner = create_planner(validator)

    start = create_start_state()
    goal = create_goal_state()

    path = planner.search(start, goal)

    assert path is None

    statistics = planner.get_statistics()

    assert statistics["kinematic_rejections"] == 1

    assert (
        statistics["steering_transition_rejections"] == 1
    )

    print(
        "[PASS] Invalid steering transition rejected"
    )


# =========================================================
# TEST 5: LEGACY MODE WITHOUT STEERING VALIDATION
# =========================================================

def test_legacy_mode():

    planner = HybridAStar(
        motion_generator=MockMotionGenerator(),
        enable_steering_validation=False,
        goal_position_tolerance=0.01,
        goal_orientation_tolerance=math.radians(1),
        max_iterations=20
    )

    start = create_start_state(
        with_steering=False
    )

    goal = create_goal_state()

    path = planner.search(start, goal)

    assert path is not None
    assert len(path) == 2

    assert (
        not path[-1].state.has_steering_configuration
    )

    print(
        "[PASS] Legacy mode remains compatible"
    )


# =========================================================
# TEST 6: VALIDATOR REQUIRED WHEN ENABLED
# =========================================================

def test_validator_required():

    try:

        HybridAStar(
            enable_steering_validation=True
        )

        assert False, (
            "Expected ValueError without sequence validator."
        )

    except ValueError:

        print(
            "[PASS] Sequence validator required when enabled"
        )


# =========================================================
# MAIN TEST EXECUTION
# =========================================================

def main():

    print("=" * 65)
    print("HYBRID A* KINEMATIC VALIDATION INTEGRATION TEST")
    print("=" * 65)

    tests = [
        test_initial_steering_required,
        test_successor_steering_propagation,
        test_kinematic_rejection,
        test_steering_transition_rejection,
        test_legacy_mode,
        test_validator_required
    ]

    passed = 0
    failed = 0

    for test in tests:

        try:

            test()
            passed += 1

        except Exception as error:

            failed += 1

            print(
                f"[FAIL] {test.__name__}: {error}"
            )

    print("-" * 65)
    print(f"Passed : {passed}/{len(tests)}")
    print(f"Failed : {failed}/{len(tests)}")

    if failed == 0:

        print(
            "ALL HYBRID A* KINEMATIC VALIDATION TESTS PASSED!"
        )

    else:

        print(
            "SOME HYBRID A* KINEMATIC VALIDATION TESTS FAILED!"
        )


if __name__ == "__main__":
    main()
