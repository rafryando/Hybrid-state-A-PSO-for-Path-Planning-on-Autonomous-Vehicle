
import math

from .motion_primitives import MotionPrimitiveGenerator


class MotionPrimitiveValidator:
    """
    Validate individual motion primitives using VehicleModel.

    Supported primitives:
    - forward
    - reverse
    - crab_left
    - crab_right
    - diagonal_left / diagonal_right (in-phase 4WS)
    - zero_turn_ccw
    - zero_turn_cw

    This validator checks steady-state primitive feasibility.

    Continuous steering transitions are handled separately by
    MotionPrimitiveTransitionValidator.
    """

    def __init__(
        self,
        vehicle_model,
        max_yaw_rate,
        max_translational_speed
    ):

        if vehicle_model is None:
            raise ValueError("VehicleModel is required.")

        if (
            not math.isfinite(max_yaw_rate)
            or max_yaw_rate <= 0
        ):
            raise ValueError(
                "Maximum yaw rate must be positive and finite."
            )

        if (
            not math.isfinite(max_translational_speed)
            or max_translational_speed <= 0
        ):
            raise ValueError(
                "Maximum translational speed must be "
                "positive and finite."
            )

        self.vehicle_model = vehicle_model
        self.max_yaw_rate = float(max_yaw_rate)
        self.max_translational_speed = float(
            max_translational_speed
        )

    # ==============================================
    # PRIMITIVE BODY VELOCITY
    # ==============================================

    @staticmethod
    def get_body_velocity(primitive):
        """
        Convert primitive into body velocity (u, v, r).

        Returns:
            u: longitudinal velocity (m/s)
            v: lateral velocity (m/s)
            r: yaw rate (rad/s)

        Delegates to MotionPrimitiveGenerator so the planner and the
        validator always use the same body-velocity definition.
        """

        try:
            return MotionPrimitiveGenerator.get_body_velocity(
                primitive
            )
        except ValueError:
            raise ValueError(
                f"Unsupported motion primitive: {primitive.direction}"
            ) from None

    # ==============================================
    # VALIDATE SINGLE PRIMITIVE
    # ==============================================

    def validate(
        self,
        primitive,
        previous_steering_angles=None,
        dt=None
    ):
        """
        Validate one motion primitive.

        Parameters:
            primitive:
                MotionPrimitive object.

            previous_steering_angles:
                Previous FL, FR, RL, RR steering angles.

            dt:
                Retained for interface compatibility.
                Steering-rate validation is performed separately.

        Returns:
            Dictionary containing validation results.
        """

        if primitive is None:
            raise ValueError("Primitive cannot be None.")

        u, v, r = self.get_body_velocity(primitive)

        translational_speed = math.hypot(u, v)

        checks = {}

        # ------------------------------------------
        # Translational speed constraint
        # ------------------------------------------

        translational_feasible = (
            translational_speed
            <= self.max_translational_speed + 1e-9
        )

        checks["translational_speed"] = {
            "feasible": translational_feasible,
            "value": translational_speed,
            "maximum": self.max_translational_speed
        }

        # ------------------------------------------
        # Yaw rate constraint
        # ------------------------------------------

        yaw_feasible = (
            abs(r) <= self.max_yaw_rate + 1e-9
        )

        checks["yaw_rate"] = {
            "feasible": yaw_feasible,
            "value": r,
            "maximum": self.max_yaw_rate
        }

        # ------------------------------------------
        # Vehicle kinematics and actuator checks
        # ------------------------------------------

        if primitive.direction in (
            "zero_turn_ccw",
            "zero_turn_cw"
        ):

            vehicle_evaluation = (
                self.vehicle_model.evaluate_zero_turn(
                    yaw_rate=r,
                    max_yaw_rate=self.max_yaw_rate,
                    previous_angles=previous_steering_angles,
                    dt=None,
                    check_steering_rate=False
                )
            )

        else:

            vehicle_evaluation = (
                self.vehicle_model.evaluate_motion(
                    u=u,
                    v=v,
                    r=r,
                    previous_angles=previous_steering_angles,
                    dt=None,
                    check_steering_rate=False
                )
            )

        # Preserve individual VehicleModel checks.
        for name, result in (
            vehicle_evaluation["checks"].items()
        ):
            checks[f"vehicle_{name}"] = result

        # ------------------------------------------
        # Overall feasibility
        # ------------------------------------------

        feasible = all(
            result["feasible"]
            for result in checks.values()
            if result is not None
        )

        violations = [
            name
            for name, result in checks.items()
            if result is not None
            and not result["feasible"]
        ]

        return {
            "primitive": primitive.name,
            "direction": primitive.direction,
            "feasible": feasible,
            "body_velocity": {
                "u": u,
                "v": v,
                "r": r
            },
            "translational_speed": translational_speed,
            "wheel_states": vehicle_evaluation["wheel_states"],
            "checks": checks,
            "violations": violations
        }

    # ==============================================
    # VALIDATE ALL PRIMITIVES
    # ==============================================

    def validate_all(
        self,
        primitives,
        previous_steering_angles=None,
        dt=None
    ):
        """
        Validate a collection of motion primitives.

        Returns:
            List of validation result dictionaries.
        """

        results = []

        for primitive in primitives:

            result = self.validate(
                primitive=primitive,
                previous_steering_angles=(
                    previous_steering_angles
                ),
                dt=dt
            )

            results.append(result)

        return results
