
import math
import warnings

import numpy as np

from environment.map import EnvironmentMap
from planning_module import (
    GoalRequest,
    ObstacleMap,
    ObstacleReport,
    PathPlanningModule,
    RouteResponse,
    VehiclePose,
    Waypoint,
    relative_to_map,
    STATUS_INVALID_REQUEST,
    STATUS_NO_PATH,
    STATUS_OK,
    STATUS_START_IN_COLLISION,
)


# ============================================================
# Test map: 60 x 20 m, straight road 10 m wide (y = 5 .. 15 m).
# ============================================================

RES = 0.25
ROAD_Y = 10.0


def create_road_environment():

    environment = EnvironmentMap(width=240, height=80, resolution=RES)

    environment.grid[:, :] = 1
    environment.grid[int(5.0 / RES):int(15.0 / RES), :] = 0

    return environment


def create_module(**kwargs):

    return PathPlanningModule(
        environment=create_road_environment(),
        **kwargs
    )


def assert_raises(exc, func, *args, **kwargs):

    try:
        func(*args, **kwargs)
    except exc:
        return

    raise AssertionError(f"Expected {exc.__name__}")


# ------------------------------------------------------------
# Messages
# ------------------------------------------------------------

def test_messages_json_round_trip():

    messages = [
        VehiclePose(x=1.5, y=-2.0, heading=0.3),
        ObstacleReport(x_rel=10.0, y_rel=0.5, radius=1.0,
                       distance=10.0, obstacle_id="mobil-1"),
        ObstacleReport(x_rel=8.0, y_rel=-1.0, width=3.0),
        GoalRequest(checkpoint_id=26),
        GoalRequest(x=12.0, y=3.0, heading=1.0),
        Waypoint(x=1.0, y=2.0, heading=0.5),
        RouteResponse(
            status=STATUS_OK, route_id=3, is_replan=True,
            waypoints=(Waypoint(0.0, 0.0, 0.0), Waypoint(1.0, 0.0, 0.0)),
            compute_time_s=0.2, message="Replan lokal",
        ),
    ]

    for message in messages:

        restored = type(message).from_json(message.to_json())

        assert restored == message, (message, restored)


def test_obstacle_width_becomes_radius():

    report = ObstacleReport(x_rel=5.0, y_rel=0.0, width=3.0)

    assert math.isclose(report.effective_radius, 1.5)

    report = ObstacleReport(x_rel=5.0, y_rel=0.0, radius=0.8, width=3.0)

    assert math.isclose(report.effective_radius, 0.8)


def test_obstacle_requires_size():

    assert_raises(ValueError, ObstacleReport, x_rel=5.0, y_rel=0.0)
    assert_raises(ValueError, ObstacleReport, x_rel=5.0, y_rel=0.0, radius=-1.0)
    assert_raises(ValueError, ObstacleReport, x_rel=math.nan, y_rel=0.0, radius=1.0)


def test_inconsistent_distance_warns():

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        ObstacleReport(x_rel=10.0, y_rel=0.0, radius=1.0, distance=20.0)

    assert any("berbeda" in str(w.message) for w in caught)

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        ObstacleReport(x_rel=10.0, y_rel=0.0, radius=1.0, distance=10.4)

    assert not caught


def test_goal_requires_id_or_xy():

    assert_raises(ValueError, GoalRequest)
    assert_raises(ValueError, GoalRequest, checkpoint_id=3, x=1.0, y=2.0)
    assert_raises(ValueError, GoalRequest, x=1.0)


def test_route_response_rejects_unknown_status():

    assert_raises(ValueError, RouteResponse, status="MAYBE",
                  route_id=0, is_replan=False)


# ------------------------------------------------------------
# Obstacles
# ------------------------------------------------------------

def test_relative_to_map_transform():

    pose = VehiclePose(x=3.0, y=4.0, heading=math.pi / 2.0)

    ahead = relative_to_map(pose, 10.0, 0.0)
    left = relative_to_map(pose, 0.0, 2.0)

    assert math.isclose(ahead[0], 3.0, abs_tol=1e-9)
    assert math.isclose(ahead[1], 14.0, abs_tol=1e-9)
    assert math.isclose(left[0], 1.0, abs_tol=1e-9)
    assert math.isclose(left[1], 4.0, abs_tol=1e-9)


def test_obstacle_map_add_and_clear():

    environment = create_road_environment()
    clean = environment.grid.copy()

    obstacles = ObstacleMap(environment, margin=1.0)

    pose = VehiclePose(x=10.0, y=ROAD_Y, heading=0.0)
    added = obstacles.add(ObstacleReport(x_rel=15.0, y_rel=0.0, radius=1.0), pose)

    assert math.isclose(added.x, 25.0) and math.isclose(added.y, ROAD_Y)
    assert environment.is_world_occupied(25.0, ROAD_Y)
    assert environment.is_world_occupied(26.9, ROAD_Y)      # inside r + margin
    assert not environment.is_world_occupied(28.0, ROAD_Y)
    assert len(obstacles) == 1

    obstacles.clear()

    assert np.array_equal(environment.grid, clean)
    assert len(obstacles) == 0


# ------------------------------------------------------------
# Module
# ------------------------------------------------------------

def test_reachable_heading_on_rotation_lattice():

    module = create_module()
    step = module.rotation_step

    for start, desired in ((0.2, 0.0), (0.2, 1.0), (-2.9, 3.0), (1.0, -1.0)):

        result = module.reachable_heading(start, desired)

        k = (result - start) / step
        diff = abs((result - desired + math.pi) % (2 * math.pi) - math.pi)

        assert math.isclose(k, round(k), abs_tol=1e-9) or math.isclose(
            abs((result - start + math.pi) % (2 * math.pi) - math.pi) / step % 1.0,
            0.0, abs_tol=1e-9
        )
        assert diff <= step / 2.0 + 1e-9


def test_replan_without_route_is_invalid():

    module = create_module()

    response = module.replan(
        VehiclePose(x=5.0, y=ROAD_Y, heading=0.0),
        [ObstacleReport(x_rel=10.0, y_rel=0.0, radius=1.0)],
    )

    assert response.status == STATUS_INVALID_REQUEST


def test_checkpoint_goal_without_campus_is_invalid():

    module = create_module()

    response = module.plan_global(
        VehiclePose(x=5.0, y=ROAD_Y, heading=0.0),
        GoalRequest(checkpoint_id=1),
    )

    assert response.status == STATUS_INVALID_REQUEST


def plan_straight(module):

    response = module.plan_global(
        VehiclePose(x=5.0, y=ROAD_Y, heading=0.0),
        GoalRequest(x=45.0, y=ROAD_Y),
    )

    assert response.status == STATUS_OK, response.message
    assert response.route_id == 1
    assert not response.is_replan

    return response


def test_plan_global_returns_collision_free_waypoints():

    module = create_module()
    response = plan_straight(module)

    first, last = response.waypoints[0], response.waypoints[-1]

    assert math.hypot(first.x - 5.0, first.y - ROAD_Y) < 1e-6
    assert math.hypot(last.x - 45.0, last.y - ROAD_Y) <= 0.5

    for w in response.waypoints:
        assert not module.checker.is_pose_collision(w.x, w.y, w.heading)


def test_mismatched_heading_turns_instead_of_crabbing():

    # Car starts facing the road edge (+y) on a road running along +x.
    # With crab as cheap as driving forward the planner used to slide
    # sideways the whole 40 m; it must now rotate and drive forward.
    module = create_module()

    response = module.plan_global(
        VehiclePose(x=5.0, y=ROAD_Y, heading=math.pi / 2.0),
        GoalRequest(x=45.0, y=ROAD_Y),
    )

    assert response.status == STATUS_OK, response.message

    moves = list(zip(response.waypoints, response.waypoints[1:]))
    forward_like = 0
    distance = 0.0

    for a, b in moves:
        step = math.hypot(b.x - a.x, b.y - a.y)
        if step < 1e-6:
            continue                      # zero-turn in place
        distance += step
        travel = math.atan2(b.y - a.y, b.x - a.x)
        off = abs((travel - b.heading + math.pi) % (2 * math.pi) - math.pi)
        if off < math.radians(5.0):
            forward_like += step

    assert forward_like / distance > 0.8, (forward_like, distance)


def test_replan_local_avoids_obstacle():

    # No time budget: this test checks the local strategy itself, and a
    # loaded machine must not push it into the global fallback.
    module = create_module(obstacle_margin=1.0, local_time_budget=None)
    plan_straight(module)

    pose = VehiclePose(x=15.0, y=ROAD_Y, heading=0.0)

    response = module.replan(
        pose,
        [ObstacleReport(x_rel=10.0, y_rel=0.0, radius=1.0, distance=10.0)],
    )

    assert response.status == STATUS_OK, response.message
    assert response.is_replan
    assert response.route_id == 2
    assert "lokal" in response.message.lower(), response.message

    for w in response.waypoints:
        assert not module.checker.is_pose_collision(w.x, w.y, w.heading)

    # Every waypoint keeps the body >= radius + margin - half width
    # (approx.) away: here simply require the centre to stay clear.
    assert min(
        math.hypot(w.x - 25.0, w.y - ROAD_Y) for w in response.waypoints
    ) > 1.0 + 1.0

    last = response.waypoints[-1]
    assert math.hypot(last.x - 45.0, last.y - ROAD_Y) <= 0.5


def test_replan_keeps_route_when_obstacle_off_route():

    module = create_module(obstacle_margin=0.5)
    plan_straight(module)

    response = module.replan(
        VehiclePose(x=15.0, y=ROAD_Y, heading=0.0),
        [ObstacleReport(x_rel=10.0, y_rel=4.6, radius=0.3)],
    )

    assert response.status == STATUS_OK
    assert "tidak memotong" in response.message


def test_replan_road_fully_blocked_is_no_path():

    module = create_module(obstacle_margin=1.0)
    plan_straight(module)

    response = module.replan(
        VehiclePose(x=15.0, y=ROAD_Y, heading=0.0),
        [ObstacleReport(x_rel=10.0, y_rel=0.0, width=12.0)],
    )

    assert response.status == STATUS_NO_PATH, response.message
    assert response.waypoints == ()


def test_replan_obstacle_on_vehicle_is_start_collision():

    module = create_module(obstacle_margin=1.0)
    plan_straight(module)

    response = module.replan(
        VehiclePose(x=15.0, y=ROAD_Y, heading=0.0),
        [ObstacleReport(x_rel=1.5, y_rel=0.0, radius=0.5)],
    )

    assert response.status == STATUS_START_IN_COLLISION


# ------------------------------------------------------------
# Node path, continuity and time-parameterized trajectory
# ------------------------------------------------------------

def build_and_validate(module):

    import visualize_hybrid_astar_trajectory as v

    nodes = list(module.active_path())

    trajectory = v.build_trajectory(
        nodes, module.generator, module.sequence_validator
    )

    return v.validate_trajectory(
        trajectory, v.create_vehicle_model(),
        module.validation_checker, module.environment,
    )


def assert_continuous(response):

    steps = [
        math.hypot(b.x - a.x, b.y - a.y)
        for a, b in zip(response.waypoints, response.waypoints[1:])
    ]

    # One primitive moves at most 1.0 m; a splice jump would be larger
    # than the step length or break the primitive endpoint check.
    assert max(steps) <= 1.0 + 1e-6, max(steps)


def test_active_path_matches_waypoints_and_builds_trajectory():

    module = create_module(obstacle_margin=1.0, local_time_budget=None)
    response = plan_straight(module)

    assert len(module.active_path()) == len(response.waypoints)

    validation = build_and_validate(module)

    assert validation["valid"], validation["violations"]
    assert validation["collision_free"]


def test_replanned_route_is_continuous_and_valid():

    module = create_module(obstacle_margin=1.0, local_time_budget=None)
    plan_straight(module)

    response = module.replan(
        VehiclePose(x=15.0, y=ROAD_Y, heading=0.0),
        [ObstacleReport(x_rel=10.0, y_rel=0.0, radius=1.0)],
    )

    assert response.status == STATUS_OK, response.message
    assert "lokal" in response.message.lower(), response.message
    assert len(module.active_path()) == len(response.waypoints)

    assert_continuous(response)

    # Validated with the obstacle still stamped in the grid.
    validation = build_and_validate(module)

    assert validation["valid"], validation["violations"]
    assert validation["collision_free"]


def test_demo_runs_without_interaction():

    import subprocess
    import sys
    import tempfile
    from pathlib import Path

    root = Path(__file__).resolve().parent

    with tempfile.TemporaryDirectory() as out:

        result = subprocess.run(
            [sys.executable, "examples/demo_path_planning_module.py",
             "--start", "23", "--goal", "45", "--obstakel", "20,0,1.0",
             "--no-show", "--out", out],
            cwd=root, capture_output=True, text=True, timeout=900,
        )

        assert result.returncode == 0, result.stderr[-2000:]

        out = Path(out)

        for name in ("route_global.json", "obstacle_report.json",
                     "route_replan.json", "demo_route.png"):
            assert (out / name).exists(), name

        replan = RouteResponse.from_json(
            (out / "route_replan.json").read_text(encoding="utf-8")
        )

        assert replan.status == STATUS_OK, replan.message
        # Global and replan trajectories are both reported valid.
        assert result.stdout.count("Valid: True") >= 2, result.stdout[-3000:]


def test_demo_interactive_can_disable_pso():

    import subprocess
    import sys
    import tempfile
    from pathlib import Path

    root = Path(__file__).resolve().parent

    # start 23, goal 45, confirm, PSO "n", four obstacle defaults.
    answers = "23\n45\ny\nn\n\n\n\n\n"

    with tempfile.TemporaryDirectory() as out:

        result = subprocess.run(
            [sys.executable, "examples/demo_path_planning_module.py",
             "--no-show", "--out", out],
            cwd=root, input=answers, capture_output=True, text=True,
            timeout=900,
        )

        assert result.returncode == 0, result.stderr[-2000:]
        assert "Hybrid A* saja (tanpa PSO)" in result.stdout
        assert "PSO:" not in result.stdout          # no smoothing ran
        assert (Path(out) / "route_replan.json").exists()
