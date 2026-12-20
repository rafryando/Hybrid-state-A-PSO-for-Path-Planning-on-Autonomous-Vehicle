
import math

from environment.map import EnvironmentMap

from planning.state import VehicleState
from planning.motion_primitives import MotionPrimitiveGenerator
from planning.collision_checker import CollisionChecker
from planning.hybrid_astar import HybridAStar


# ============================================================
# TEST CONFIGURATION
# ============================================================

INITIAL_STATE = VehicleState(
    x=2.0,
    y=2.0,
    theta=0.0
)

MAP_WIDTH = 500
MAP_HEIGHT = 500
MAP_RESOLUTION = 0.01

VEHICLE_LENGTH = 0.60
VEHICLE_WIDTH = 0.40
SAFETY_MARGIN = 0.05

ROTATION_RATE = math.radians(30.0)
PRIMITIVE_DURATION = 1.0


# ============================================================
# FACTORY
# ============================================================

def create_generator():

    return MotionPrimitiveGenerator(
        speed=0.5,
        duration=PRIMITIVE_DURATION,
        rotation_rate=ROTATION_RATE
    )


def create_collision_checker(environment):

    return CollisionChecker(
        environment=environment,
        vehicle_length=VEHICLE_LENGTH,
        vehicle_width=VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN
    )


def find_primitive(generator, direction):

    for primitive in generator.primitives:

        if primitive.direction == direction:
            return primitive

    raise ValueError(
        f"Primitive '{direction}' was not found."
    )


# ============================================================
# TEST 1
# SUCCESSOR MATCHES EXACT TRAJECTORY ENDPOINT
# ============================================================

def test_successor_matches_sampled_endpoint():

    generator = create_generator()

    state = INITIAL_STATE

    for primitive in generator.primitives:

        successor = generator.generate_successor(
            state,
            primitive
        )

        endpoint = generator.generate_state_at_time(
            state=state,
            primitive=primitive,
            elapsed_time=primitive.duration
        )

        assert successor.distance_to(endpoint) < 1e-10

        assert (
            successor.orientation_difference(endpoint)
            < 1e-10
        )

    print(
        "[PASS] Successor matches exact sampled endpoint"
    )


# ============================================================
# TEST 2
# FORWARD / REVERSE / CRAB-LEFT MIDPOINT
# ============================================================

def test_translational_midpoint_sampling():

    generator = create_generator()

    forward = find_primitive(
        generator,
        "forward"
    )

    reverse = find_primitive(
        generator,
        "reverse"
    )

    crab_left = find_primitive(
        generator,
        "crab_left"
    )

    forward_mid = generator.generate_state_at_time(
        INITIAL_STATE,
        forward,
        0.5
    )

    reverse_mid = generator.generate_state_at_time(
        INITIAL_STATE,
        reverse,
        0.5
    )

    crab_mid = generator.generate_state_at_time(
        INITIAL_STATE,
        crab_left,
        0.5
    )

    assert math.isclose(
        forward_mid.x,
        2.25,
        abs_tol=1e-10
    )

    assert math.isclose(
        reverse_mid.x,
        1.75,
        abs_tol=1e-10
    )

    assert math.isclose(
        crab_mid.y,
        2.25,
        abs_tol=1e-10
    )

    assert math.isclose(
        forward_mid.y,
        2.0,
        abs_tol=1e-10
    )

    assert math.isclose(
        crab_mid.x,
        2.0,
        abs_tol=1e-10
    )

    print(
        "[PASS] Forward, reverse and crab-left midpoint sampling"
    )


# ============================================================
# TEST 3
# ZERO-TURN MIDPOINT
# ============================================================

def test_zero_turn_midpoint_sampling():

    generator = create_generator()

    primitive = find_primitive(
        generator,
        "zero_turn_ccw"
    )

    midpoint = generator.generate_state_at_time(
        INITIAL_STATE,
        primitive,
        0.5
    )

    expected_theta = math.radians(15.0)

    assert math.isclose(
        midpoint.x,
        INITIAL_STATE.x,
        abs_tol=1e-10
    )

    assert math.isclose(
        midpoint.y,
        INITIAL_STATE.y,
        abs_tol=1e-10
    )

    assert math.isclose(
        midpoint.theta,
        expected_theta,
        abs_tol=1e-10
    )

    print(
        "[PASS] Zero-turn midpoint sampling"
    )


# ============================================================
# TEST 4
# TRAJECTORY SAMPLE COUNT AND BOUNDARIES
# ============================================================

def test_trajectory_sample_structure():

    generator = create_generator()

    for primitive in generator.primitives:

        samples = generator.sample_trajectory(
            state=INITIAL_STATE,
            primitive=primitive,
            number_of_steps=20
        )

        assert len(samples) == 21

        assert (
            samples[0].distance_to(INITIAL_STATE)
            < 1e-10
        )

        expected_endpoint = generator.generate_successor(
            INITIAL_STATE,
            primitive
        )

        assert (
            samples[-1].distance_to(expected_endpoint)
            < 1e-10
        )

        assert (
            samples[-1].orientation_difference(
                expected_endpoint
            )
            < 1e-10
        )

    print(
        "[PASS] Trajectory sample count and endpoints"
    )


# ============================================================
# TEST 5
# ROTATIONAL SWEEP COLLISION
# ============================================================

def test_rotation_sweep_collision():

    environment = EnvironmentMap(
        width=MAP_WIDTH,
        height=MAP_HEIGHT,
        resolution=MAP_RESOLUTION,
        origin_x=0.0,
        origin_y=0.0
    )

    # A small obstacle is placed at:
    #
    # x = [2.25, 2.26] m
    # y = [2.31, 2.32] m
    #
    # It is outside the footprint at:
    # theta = 0 degrees
    # theta = 30 degrees
    #
    # It intersects the footprint at approximately
    # theta = 15 degrees.

    environment.grid[231, 225] = 1

    checker = create_collision_checker(
        environment
    )

    generator = create_generator()

    primitive = find_primitive(
        generator,
        "zero_turn_ccw"
    )

    start = INITIAL_STATE

    end = generator.generate_successor(
        start,
        primitive
    )

    # Both endpoints must be collision-free.

    assert not checker.is_pose_collision(
        start.x,
        start.y,
        start.theta
    )

    assert not checker.is_pose_collision(
        end.x,
        end.y,
        end.theta
    )

    planner = HybridAStar(
        collision_checker=checker,
        collision_check_step=MAP_RESOLUTION / 2.0
    )

    # The intermediate rotational sweep must be detected.

    collision = planner.is_motion_collision(
        start_state=start,
        end_state=end,
        primitive=primitive
    )

    assert collision is True

    print(
        "[PASS] Rotational sweep collision detected "
        "between collision-free endpoints"
    )


# ============================================================
# TEST 6
# EXACT PRIMITIVE COLLISION SAMPLING INTEGRATION
# ============================================================

def test_primitive_collision_sampling_integration():

    environment = EnvironmentMap(
        width=100,
        height=100,
        resolution=0.1,
        origin_x=0.0,
        origin_y=0.0
    )

    checker = create_collision_checker(
        environment
    )

    generator = create_generator()

    start = VehicleState(
        x=2.0,
        y=2.0,
        theta=0.0
    )

    primitive = find_primitive(
        generator,
        "crab_left"
    )

    end = generator.generate_successor(
        start,
        primitive
    )

    planner = HybridAStar(
        motion_generator=generator,
        collision_checker=checker,
        collision_check_step=0.05
    )

    assert not planner.is_motion_collision(
        start_state=start,
        end_state=end,
        primitive=primitive
    )

    print(
        "[PASS] Exact primitive collision sampling integration"
    )


# ============================================================
# TEST RUNNER
# ============================================================

def run_tests():

    tests = [
        (
            "Exact endpoint consistency",
            test_successor_matches_sampled_endpoint
        ),
        (
            "Translational midpoint sampling",
            test_translational_midpoint_sampling
        ),
        (
            "Zero-turn midpoint sampling",
            test_zero_turn_midpoint_sampling
        ),
        (
            "Trajectory sample structure",
            test_trajectory_sample_structure
        ),
        (
            "Rotational sweep collision",
            test_rotation_sweep_collision
        ),
        (
            "Primitive collision sampling integration",
            test_primitive_collision_sampling_integration
        )
    ]

    passed = 0
    failed = 0

    print("=" * 72)
    print("HYBRID A* EXACT MOTION PRIMITIVE SAMPLING TEST")
    print("=" * 72)

    for name, test_function in tests:

        print()
        print(f"TEST: {name}")

        try:

            test_function()

            passed += 1

        except Exception as error:

            failed += 1

            print(
                f"[FAIL] {name}: "
                f"{type(error).__name__}: {error}"
            )

    print()
    print("=" * 72)
    print("SAMPLING TEST SUMMARY")
    print("=" * 72)

    print(f"Passed : {passed}/{len(tests)}")
    print(f"Failed : {failed}/{len(tests)}")

    if failed == 0:

        print(
            "ALL EXACT MOTION SAMPLING TESTS PASSED!"
        )

    else:

        print(
            "SOME SAMPLING TESTS FAILED."
        )

        raise SystemExit(1)


if __name__ == "__main__":
    run_tests()
