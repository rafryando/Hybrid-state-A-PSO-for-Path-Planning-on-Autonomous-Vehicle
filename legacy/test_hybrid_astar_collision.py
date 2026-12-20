
from environment.map import EnvironmentMap

from planning.state import VehicleState
from planning.hybrid_astar import HybridAStar
from planning.collision_checker import CollisionChecker


# ============================================================
# TEST CONFIGURATION
# ============================================================

MAP_WIDTH = 60
MAP_HEIGHT = 40
MAP_RESOLUTION = 0.1

VEHICLE_LENGTH = 0.4
VEHICLE_WIDTH = 0.3
SAFETY_MARGIN = 0.05


def create_environment():

    return EnvironmentMap(
        width=MAP_WIDTH,
        height=MAP_HEIGHT,
        resolution=MAP_RESOLUTION,
        origin_x=0.0,
        origin_y=0.0
    )


def create_collision_checker(environment):

    return CollisionChecker(
        environment=environment,
        vehicle_length=VEHICLE_LENGTH,
        vehicle_width=VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN
    )


def create_planner(collision_checker):

    return HybridAStar(
        collision_checker=collision_checker,
        collision_check_step=MAP_RESOLUTION / 2.0,
        max_iterations=10000
    )


def print_result(test_name, passed):

    if passed:
        print(f"[PASS] {test_name}")
    else:
        print(f"[FAIL] {test_name}")

    return passed


# ============================================================
# TEST 1: FREE MAP
# ============================================================

def test_free_map():

    environment = create_environment()

    checker = create_collision_checker(environment)

    planner = create_planner(checker)

    start = VehicleState(
        x=1.0,
        y=1.0,
        theta=0.0
    )

    goal = VehicleState(
        x=3.0,
        y=1.0,
        theta=0.0
    )

    path = planner.search(start, goal)

    passed = (
        path is not None
        and planner.validate_path(path)
    )

    return print_result(
        "Free map path planning",
        passed
    )


# ============================================================
# TEST 2: OBSTACLE AVOIDANCE
# ============================================================

def test_obstacle_avoidance():

    environment = create_environment()

    # Obstacle in the direct forward route.
    environment.add_obstacle(
        x1=22,
        y1=8,
        x2=28,
        y2=12
    )

    checker = create_collision_checker(environment)

    planner = create_planner(checker)

    start = VehicleState(
        x=1.0,
        y=1.0,
        theta=0.0
    )

    goal = VehicleState(
        x=4.0,
        y=1.5,
        theta=0.0
    )

    path = planner.search(start, goal)

    passed = (
        path is not None
        and planner.validate_path(path)
        and planner.collision_rejections > 0
    )

    if path is not None:
        print(
            f"       Path nodes           : {len(path)}"
        )

        print(
            f"       Collision rejections : "
            f"{planner.collision_rejections}"
        )

        print(
            f"       Path cost            : "
            f"{planner.path_cost:.3f}"
        )

    return print_result(
        "Obstacle avoidance",
        passed
    )


# ============================================================
# TEST 3: COMPLETELY BLOCKED MAP
# ============================================================

def test_blocked_map():

    environment = create_environment()

    # Create a vertical wall across the entire map.
    environment.add_obstacle(
        x1=24,
        y1=0,
        x2=26,
        y2=MAP_HEIGHT
    )

    checker = create_collision_checker(environment)

    planner = create_planner(checker)

    start = VehicleState(
        x=1.0,
        y=2.0,
        theta=0.0
    )

    goal = VehicleState(
        x=4.0,
        y=2.0,
        theta=0.0
    )

    path = planner.search(start, goal)

    passed = path is None

    print(
        f"       Search iterations : {planner.iterations}"
    )

    print(
        f"       Collision rejects : "
        f"{planner.collision_rejections}"
    )

    return print_result(
        "Completely blocked map",
        passed
    )


# ============================================================
# TEST 4: COLLIDING START POSITION
# ============================================================

def test_colliding_start():

    environment = create_environment()

    # Place an obstacle directly under the start position.
    environment.add_obstacle(
        x1=8,
        y1=8,
        x2=12,
        y2=12
    )

    checker = create_collision_checker(environment)

    planner = create_planner(checker)

    start = VehicleState(
        x=1.0,
        y=1.0,
        theta=0.0
    )

    goal = VehicleState(
        x=3.0,
        y=1.0,
        theta=0.0
    )

    path = planner.search(start, goal)

    passed = path is None

    return print_result(
        "Colliding start position rejected",
        passed
    )


# ============================================================
# TEST 5: INTERMEDIATE MOTION COLLISION
# ============================================================

def test_intermediate_motion_collision():

    environment = create_environment()

    environment.add_obstacle(
        x1=22,
        y1=8,
        x2=28,
        y2=12
    )

    checker = create_collision_checker(environment)

    planner = create_planner(checker)

    start = VehicleState(
        x=1.0,
        y=1.0,
        theta=0.0
    )

    end = VehicleState(
        x=4.0,
        y=1.0,
        theta=0.0
    )

    # The endpoints may be free, but the motion
    # between them crosses the obstacle.
    collision = planner.is_motion_collision(
        start,
        end
    )

    passed = collision is True

    return print_result(
        "Intermediate motion collision detection",
        passed
    )


# ============================================================
# MAIN TEST EXECUTION
# ============================================================

if __name__ == "__main__":

    print("\n========================================")
    print(" HYBRID A* COLLISION INTEGRATION TEST")
    print("========================================\n")

    results = []

    results.append(test_free_map())

    results.append(test_obstacle_avoidance())

    results.append(test_blocked_map())

    results.append(test_colliding_start())

    results.append(test_intermediate_motion_collision())

    passed_count = sum(results)

    total_count = len(results)

    print("\n========================================")
    print(" TEST SUMMARY")
    print("========================================")

    print(
        f"Passed : {passed_count}/{total_count}"
    )

    print(
        f"Failed : {total_count - passed_count}/{total_count}"
    )

    if passed_count == total_count:

        print("\nALL HYBRID A* COLLISION TESTS PASSED!")

    else:

        print("\nSOME TESTS FAILED. CHECK IMPLEMENTATION.")
