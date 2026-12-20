
import math

import config

from environment.map import EnvironmentMap
from planning.state import VehicleState
from planning.hybrid_astar import HybridAStar
from planning.collision_checker import CollisionChecker
from planning.motion_primitives import (
    MotionPrimitive,
    MotionPrimitiveGenerator
)
from planning.motion_primitive_validator import (
    MotionPrimitiveValidator
)
from vehicle.vehicle_model import VehicleModel


# ============================================================
# Tests for crab_right and in-phase diagonal primitives
# (golf cart 4WS/4WIS target).
# ============================================================

DIAGONAL_30 = math.radians(30.0)


def assert_raises_value_error(func, *args, **kwargs):

    try:
        func(*args, **kwargs)
    except ValueError:
        return

    raise AssertionError("Expected ValueError")


def get_primitive(generator, name):

    return next(
        p for p in generator.primitives
        if p.name == name
    )


def create_validator():

    vehicle = VehicleModel(
        wheelbase=config.SIM_WHEELBASE,
        track_width=config.SIM_TRACK_WIDTH,
        wheel_radius=config.SIM_WHEEL_RADIUS,
        max_steering_angle=config.SIM_MAX_STEERING_ANGLE,
        max_steering_rate=config.SIM_MAX_STEERING_RATE,
        max_wheel_angular_speed=config.SIM_MAX_WHEEL_SPEED
    )

    return MotionPrimitiveValidator(
        vehicle_model=vehicle,
        max_yaw_rate=config.SIM_MAX_YAW_RATE,
        max_translational_speed=config.SIM_MAX_TRANSLATIONAL_SPEED
    )


# ------------------------------------------------------------
# Primitive set and ordering
# ------------------------------------------------------------

def test_default_set_keeps_original_order_and_adds_crab_right():

    generator = MotionPrimitiveGenerator()

    names = [p.name for p in generator.primitives]

    assert names == [
        "forward",
        "reverse",
        "crab_left",
        "zero_turn_ccw",
        "zero_turn_cw",
        "crab_right"
    ]


def test_diagonal_primitives_appended_in_left_right_pairs():

    generator = MotionPrimitiveGenerator(
        diagonal_angles=(math.radians(15.0), DIAGONAL_30)
    )

    names = [p.name for p in generator.primitives]

    assert names[:6] == [
        "forward",
        "reverse",
        "crab_left",
        "zero_turn_ccw",
        "zero_turn_cw",
        "crab_right"
    ]

    assert names[6:] == [
        "diagonal_left_15",
        "diagonal_right_15",
        "diagonal_left_30",
        "diagonal_right_30"
    ]


def test_invalid_diagonal_angle_rejected():

    for angle in (0.0, math.pi / 2.0, -0.1, math.inf, True):

        assert_raises_value_error(
            MotionPrimitiveGenerator,
            diagonal_angles=(angle,)
        )


def test_invalid_slip_angle_on_primitive_rejected():

    assert_raises_value_error(
        MotionPrimitive,
        name="bad",
        direction="diagonal_left",
        speed=0.5,
        duration=1.0,
        slip_angle=2.0
    )


# ------------------------------------------------------------
# Kinematics
# ------------------------------------------------------------

def test_crab_right_mirrors_crab_left():

    generator = MotionPrimitiveGenerator(speed=0.5, duration=2.0)

    start = VehicleState(x=0.0, y=0.0, theta=0.0)

    left = generator.generate_successor(
        start, get_primitive(generator, "crab_left")
    )

    right = generator.generate_successor(
        start, get_primitive(generator, "crab_right")
    )

    assert math.isclose(left.y, 1.0, abs_tol=1e-9)
    assert math.isclose(right.y, -1.0, abs_tol=1e-9)
    assert math.isclose(right.x, 0.0, abs_tol=1e-9)
    assert math.isclose(right.theta, 0.0, abs_tol=1e-9)


def test_crab_right_is_body_frame():

    # Heading +90 deg: body-right points to world +x.
    generator = MotionPrimitiveGenerator(speed=0.5, duration=2.0)

    start = VehicleState(x=0.0, y=0.0, theta=math.pi / 2.0)

    end = generator.generate_successor(
        start, get_primitive(generator, "crab_right")
    )

    assert math.isclose(end.x, 1.0, abs_tol=1e-9)
    assert math.isclose(end.y, 0.0, abs_tol=1e-9)


def test_diagonal_endpoint_keeps_heading():

    generator = MotionPrimitiveGenerator(
        speed=0.5,
        duration=2.0,
        diagonal_angles=(DIAGONAL_30,)
    )

    start = VehicleState(x=1.0, y=2.0, theta=0.0)

    for side, sign in (("left", 1.0), ("right", -1.0)):

        end = generator.generate_successor(
            start, get_primitive(generator, f"diagonal_{side}_30")
        )

        assert math.isclose(
            end.x, 1.0 + math.cos(DIAGONAL_30), abs_tol=1e-9
        )
        assert math.isclose(
            end.y, 2.0 + sign * math.sin(DIAGONAL_30), abs_tol=1e-9
        )
        assert math.isclose(end.theta, 0.0, abs_tol=1e-9)


# ------------------------------------------------------------
# Validator (golf cart parameters from config)
# ------------------------------------------------------------

def test_validator_body_velocity_matches_generator():

    generator = MotionPrimitiveGenerator(diagonal_angles=(DIAGONAL_30,))

    for primitive in generator.primitives:

        assert (
            MotionPrimitiveValidator.get_body_velocity(primitive)
            == MotionPrimitiveGenerator.get_body_velocity(primitive)
        )


def test_new_primitives_feasible_for_golf_cart():

    generator = MotionPrimitiveGenerator(diagonal_angles=(DIAGONAL_30,))

    validator = create_validator()

    for name in ("crab_right", "diagonal_left_30", "diagonal_right_30"):

        result = validator.validate(get_primitive(generator, name))

        assert result["feasible"], (name, result["violations"])


def test_diagonal_steers_all_wheels_in_phase():

    generator = MotionPrimitiveGenerator(diagonal_angles=(DIAGONAL_30,))

    validator = create_validator()

    result = validator.validate(
        get_primitive(generator, "diagonal_left_30")
    )

    angles = [
        wheel["steering_angle"]
        for wheel in result["wheel_states"].values()
    ]

    assert all(
        math.isclose(a, DIAGONAL_30, abs_tol=1e-9)
        for a in angles
    ), angles


# ------------------------------------------------------------
# Planning with the golf cart footprint
# ------------------------------------------------------------

def test_planner_uses_diagonal_for_lateral_offset():

    # 20 x 10 m free map, golf cart footprint from config.
    environment = EnvironmentMap(
        width=200, height=100, resolution=0.1
    )

    checker = CollisionChecker(
        environment=environment,
        vehicle_length=config.SIM_VEHICLE_LENGTH,
        vehicle_width=config.SIM_VEHICLE_WIDTH,
        safety_margin=0.05
    )

    generator = MotionPrimitiveGenerator(
        speed=0.5,
        duration=2.0,
        rotation_rate=math.radians(15.0),
        diagonal_angles=(DIAGONAL_30,)
    )

    planner = HybridAStar(
        motion_generator=generator,
        collision_checker=checker,
        max_iterations=5000
    )

    start = VehicleState(x=4.0, y=4.0, theta=0.0)

    # Two diagonal_left_30 steps: same heading, 1 m to the left.
    goal = VehicleState(
        x=4.0 + 2.0 * math.cos(DIAGONAL_30),
        y=4.0 + 2.0 * math.sin(DIAGONAL_30),
        theta=0.0
    )

    path = planner.search(start, goal)

    assert path is not None

    used = [node.primitive.name for node in path[1:]]

    assert any(name.startswith("diagonal_left") for name in used), used

    for node in path:
        assert not checker.is_pose_collision(
            node.state.x, node.state.y, node.state.theta
        )
