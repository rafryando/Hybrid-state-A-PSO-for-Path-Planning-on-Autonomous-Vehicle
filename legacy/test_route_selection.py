
from pathlib import Path

from environment.campus_data import CampusData
from planning.checkpoint_validator import CheckpointValidator
from planning.route_selection import build_campus_route


HERE = Path(__file__).resolve().parent

campus = CampusData.load(
    HERE / "campus_map.pgm",
    HERE / "campus_nodes.json"
)

validator = CheckpointValidator(
    campus_data=campus,
    vehicle_length=0.40,
    vehicle_width=0.30,
    safety_margin=0.05,
    test_orientation=0.0
)


def test_valid_route():

    route = build_campus_route(
        campus,
        validator,
        start_id=0,
        goal_id=36
    )

    assert route.start_id == 0
    assert route.goal_id == 36

    assert route.start_state.x == campus.get_checkpoint(0).x
    assert route.goal_state.x == campus.get_checkpoint(36).x

    print("[PASS] Valid route creation")


def test_euclidean_distance():

    route = build_campus_route(
        campus,
        validator,
        start_id=0,
        goal_id=36
    )

    assert route.euclidean_distance > 0

    print(
        f"[PASS] Euclidean distance: "
        f"{route.euclidean_distance:.3f} m"
    )


def test_invalid_start():

    try:
        build_campus_route(
            campus,
            validator,
            start_id=4,
            goal_id=36
        )

    except ValueError:
        print("[PASS] Invalid start rejected")

    else:
        raise AssertionError("Invalid start should be rejected")


def test_invalid_goal():

    try:
        build_campus_route(
            campus,
            validator,
            start_id=0,
            goal_id=17
        )

    except ValueError:
        print("[PASS] Invalid goal rejected")

    else:
        raise AssertionError("Invalid goal should be rejected")


def test_same_start_goal():

    try:
        build_campus_route(
            campus,
            validator,
            start_id=0,
            goal_id=0
        )

    except ValueError:
        print("[PASS] Same start and goal rejected")

    else:
        raise AssertionError("Same start and goal should be rejected")


def test_custom_heading():

    route = build_campus_route(
        campus,
        validator,
        start_id=0,
        goal_id=36,
        start_heading=0.5,
        goal_heading=1.0
    )

    assert abs(route.start_state.theta - 0.5) < 1e-9
    assert abs(route.goal_state.theta - 1.0) < 1e-9

    print("[PASS] Custom heading assignment")


def test_invalid_heading():

    try:
        build_campus_route(
            campus,
            validator,
            start_id=0,
            goal_id=36,
            start_heading=float("nan")
        )

    except ValueError:
        print("[PASS] Invalid heading rejected")

    else:
        raise AssertionError("Invalid heading should be rejected")


if __name__ == "__main__":

    tests = [
        test_valid_route,
        test_euclidean_distance,
        test_invalid_start,
        test_invalid_goal,
        test_same_start_goal,
        test_custom_heading,
        test_invalid_heading
    ]

    passed = 0
    failed = 0

    print("=" * 60)
    print("       CAMPUS ROUTE SELECTION TEST")
    print("=" * 60)

    for test in tests:

        try:
            test()
            passed += 1

        except Exception as error:
            failed += 1
            print(f"[FAIL] {test.__name__}: {error}")

    print("\n" + "=" * 60)
    print("TEST SUMMARY")
    print("=" * 60)

    print(f"Passed: {passed}/{len(tests)}")
    print(f"Failed: {failed}/{len(tests)}")

    if failed == 0:
        print("\nALL ROUTE SELECTION TESTS PASSED!")
    else:
        print("\nSOME TESTS FAILED!")
