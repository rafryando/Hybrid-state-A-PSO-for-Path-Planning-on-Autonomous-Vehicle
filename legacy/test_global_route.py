
import math

import visualize_hybrid_astar_trajectory as v

from environment.map import EnvironmentMap
from planning_module import (
    GoalRequest,
    PathPlanningModule,
    VehiclePose,
    STATUS_NO_PATH,
    STATUS_OK,
)
from planning_module.global_route import (
    arc_lengths,
    center_on_road,
    coarse_grid_path,
    feasible_goal,
)


# ============================================================
# Long L-shaped road (no direct Hybrid A* needed to fail here; the
# point is that long routes are split into segments and stay valid).
#
# 160 x 120 m map, 0.5 m/cell, roads 8 m wide:
#   horizontal y = 6..14 m, x = 2..156 m
#   vertical   x = 146..154 m, y = 6..116 m
# ============================================================

RES = 0.5


def create_l_road(island=False):

    env = EnvironmentMap(width=320, height=240, resolution=RES)
    env.grid[:, :] = 1

    def free(x0, x1, y0, y1):
        env.grid[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = 0

    free(2, 156, 6, 14)
    free(146, 154, 6, 116)

    if island:
        free(20, 40, 60, 80)          # unreachable free patch

    return env


def create_module(env):

    return PathPlanningModule(environment=env, segment_length=40.0)


def test_coarse_path_follows_road():

    env = create_l_road()
    path = coarse_grid_path(env, 0.65, (10.0, 10.0), (150.0, 110.0))

    assert path is not None
    assert math.hypot(path[0][0] - 10.0, path[0][1] - 10.0) < 1e-9
    assert math.hypot(path[-1][0] - 150.0, path[-1][1] - 110.0) < 1e-9

    # Shortest road distance is ~140 + 100 m; no shortcut through walls.
    length = arc_lengths(path)[-1]
    assert 230.0 < length < 260.0, length

    for x, y in path:
        assert not env.is_world_occupied(x, y)


def test_coarse_path_unreachable_is_none():

    env = create_l_road(island=True)

    assert coarse_grid_path(env, 0.65, (10.0, 10.0), (30.0, 70.0)) is None


def test_center_on_road_moves_to_middle():

    env = create_l_road()
    module = create_module(env)

    # Point 2.5 m off-centre on the horizontal road (centre y = 10).
    placed = center_on_road(module.checker, 60.0, 12.5, 0.0)

    assert placed is not None
    assert abs(placed[1] - 10.0) <= 0.25, placed


def test_feasible_goal_shifts_off_road_goal():

    env = create_l_road()
    module = create_module(env)

    # Goal coordinate 6 m above the road top edge (inside the wall).
    path = coarse_grid_path(env, 0.65, (10.0, 10.0), (80.0, 20.0))
    assert path is not None

    placed = feasible_goal(path, module.checker, 0.0)

    assert placed is not None
    x, y, shift = placed
    assert shift > 0.0
    assert not module.checker.is_pose_collision(x, y, 0.0)


def test_long_route_is_segmented_continuous_and_valid():

    env = create_l_road()
    module = create_module(env)

    response = module.plan_global(
        VehiclePose(x=10.0, y=10.0, heading=0.0),
        GoalRequest(x=150.0, y=110.0),
    )

    assert response.status == STATUS_OK, response.message
    assert "segmen" in response.message, response.message
    assert module.last_statistics.get("segments", 1) >= 5

    last = response.waypoints[-1]
    assert math.hypot(last.x - 150.0, last.y - 110.0) <= 0.6

    steps = [
        math.hypot(b.x - a.x, b.y - a.y)
        for a, b in zip(response.waypoints, response.waypoints[1:])
    ]
    assert max(steps) <= 1.0 + 1e-6

    trajectory = v.build_trajectory(
        list(module.active_path()), module.generator, module.sequence_validator
    )
    validation = v.validate_trajectory(
        trajectory, v.create_vehicle_model(), module.validation_checker, env
    )

    assert validation["valid"], validation["violations"]
    assert validation["collision_free"]


def test_goal_heading_follows_road_when_not_given():

    env = create_l_road()
    module = create_module(env)

    response = module.plan_global(
        VehiclePose(x=10.0, y=10.0, heading=0.0),
        GoalRequest(x=150.0, y=110.0),
    )

    assert response.status == STATUS_OK, response.message

    # Vertical road at the goal: heading ~ +90 deg (on the 30 deg lattice
    # from start heading 0, +90 is exactly reachable).
    assert abs(response.waypoints[-1].heading - math.pi / 2.0) < math.radians(5.0)


def test_unreachable_goal_is_no_path_fast():

    env = create_l_road(island=True)
    module = create_module(env)

    response = module.plan_global(
        VehiclePose(x=10.0, y=10.0, heading=0.0),
        GoalRequest(x=30.0, y=70.0),
    )

    assert response.status == STATUS_NO_PATH
    assert "tidak terjangkau" in response.message
    assert response.compute_time_s < 5.0


def test_planning_margin_covers_sampling_gap():

    # Hybrid A* samples the footprint every collision_check_step; between
    # samples the body moves <= half a step, so the planning margin must
    # exceed the validation margin by that much.
    env = create_l_road()
    module = create_module(env)

    step = v.get_collision_check_step(env)

    assert math.isclose(
        module.checker.safety_margin,
        module.validation_checker.safety_margin + step / 2.0,
    )
