
import math

import numpy as np

import visualize_hybrid_astar_trajectory as v

from planning_module import (
    GoalRequest,
    ObstacleReport,
    PathPlanningModule,
    VehiclePose,
    STATUS_OK,
)
from planning_module.pso_smoother import PSOParameters, PSOPathSmoother
from test_global_route import create_l_road


# ============================================================
# PSO smoothing of Hybrid A* paths (standard PSO, fixed seed).
# Uses the L-shaped test road from test_global_route.py.
# ============================================================

FAST = PSOParameters(particles=16, iterations=30)


def plan_l_road(pso=True):

    env = create_l_road()
    module = PathPlanningModule(
        environment=env, pso_smoothing=pso, pso_params=FAST,
        local_time_budget=None,
    )

    response = module.plan_global(
        VehiclePose(x=10.0, y=10.0, heading=0.0),
        GoalRequest(x=150.0, y=110.0),
    )

    assert response.status == STATUS_OK, response.message

    return module, response


def lateral_samples(trajectory):

    return sum(1 for p in trajectory.points if abs(p.vy) > 1e-9)


def test_pso_route_is_valid_forward_motion():

    module, response = plan_l_road()

    trajectory, validation = module.active_trajectory()

    assert trajectory is not None, response.message
    assert validation["valid"], validation["violations"]
    assert validation["collision_free"]
    assert validation["kinematically_feasible"]

    # Smooth curve driven forward: no crab/diagonal, no steering stops.
    assert lateral_samples(trajectory) == 0
    assert trajectory.steering_transition_duration == 0.0

    # Ends at the goal (Hybrid A* tolerance 0.5 m + follower 0.1 m).
    last = response.waypoints[-1]
    assert math.hypot(last.x - 150.0, last.y - 110.0) <= 0.6


def test_pso_is_faster_than_raw_hybrid_astar():

    module, _ = plan_l_road()

    smooth, _ = module.active_trajectory()
    raw = v.build_trajectory(
        list(module.active_path()), module.generator, module.sequence_validator
    )

    assert smooth.duration < raw.duration
    assert module.last_pso.cost_optimized <= module.last_pso.cost_reference


def test_published_waypoints_are_continuous():

    _, response = plan_l_road()

    steps = [
        math.hypot(b.x - a.x, b.y - a.y)
        for a, b in zip(response.waypoints, response.waypoints[1:])
    ]

    assert max(steps) <= 1.0 + 1e-6


def test_pso_disabled_keeps_hybrid_astar_route():

    module, response = plan_l_road(pso=False)

    trajectory, validation = module.active_trajectory()

    assert trajectory is None and validation is None
    assert len(response.waypoints) == len(module.active_path())


def test_pso_is_deterministic_with_fixed_seed():

    env = create_l_road()
    module = PathPlanningModule(environment=env, pso_smoothing=False)
    module.plan_global(
        VehiclePose(x=10.0, y=10.0, heading=0.0),
        GoalRequest(x=150.0, y=110.0),
    )

    xy = np.array([[n.state.x, n.state.y] for n in module.active_path()])

    smoother = PSOPathSmoother(
        env, module.vehicle_model, module.validation_checker,
        speed=v.PRIMITIVE_SPEED, params=FAST,
    )

    a = smoother.smooth(xy, 0.0)
    b = smoother.smooth(xy, 0.0)

    assert a.ok and b.ok
    assert a.cost_optimized == b.cost_optimized
    assert np.allclose(a.path_xy, b.path_xy)


def test_replan_after_pso_stays_local():

    # The vehicle stands on the PSO curve with a heading that is not on
    # the Hybrid A* 30 deg lattice; the module must rotate in place to
    # align and keep the replan local.
    module, response = plan_l_road()

    pose_wp = response.waypoints[30]
    pose = VehiclePose(x=pose_wp.x, y=pose_wp.y, heading=pose_wp.heading)

    # Obstacle on the right half of the 8 m road: r + margin = 2 m leaves
    # a 4 m gap on the left. (Centred, both gaps would be 2 m, which the
    # 0.5 m grid heuristic erodes shut.)
    replan = module.replan(
        pose, [ObstacleReport(x_rel=12.0, y_rel=-2.0, radius=1.0)]
    )

    assert replan.status == STATUS_OK, replan.message
    assert "lokal" in replan.message.lower(), replan.message

    trajectory, validation = module.active_trajectory()
    if trajectory is not None:
        assert validation["valid"], validation["violations"]
