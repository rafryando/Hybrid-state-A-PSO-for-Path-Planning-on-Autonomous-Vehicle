
from .kinematics import VehicleKinematics
from .wheel_kinematics import WheelKinematics
from .constraints import VehicleConstraints

from .zero_turn_kinematics import ZeroTurnKinematics
from .zero_turn_validator import ZeroTurnValidator


class VehicleModel:
    """
    Integrated body-level and wheel-level model
    for a 4WID-4WIS Autonomous Vehicle.
    """

    def __init__(
        self,
        wheelbase,
        track_width,
        wheel_radius,
        max_steering_angle,
        max_steering_rate,
        max_wheel_angular_speed
    ):

        self.body = VehicleKinematics()

        self.wheelbase = wheelbase
        self.track_width = track_width
        self.wheel_radius = wheel_radius

        self.wheels = WheelKinematics(
            wheelbase,
            track_width,
            wheel_radius
        )

        self.constraints = VehicleConstraints()

        self.max_steering_angle = max_steering_angle
        self.max_steering_rate = max_steering_rate
        self.max_wheel_angular_speed = max_wheel_angular_speed

        self.zero_turn_kinematics = ZeroTurnKinematics(
            wheelbase=wheelbase,
            track_width=track_width,
            wheel_radius=wheel_radius
        )

    @staticmethod
    def _validate_rate_options(
        previous_angles,
        dt,
        check_steering_rate
    ):
        if not isinstance(check_steering_rate, bool):
            raise ValueError(
                "check_steering_rate must be a boolean."
            )

        if check_steering_rate and previous_angles is not None:
            if (
                isinstance(dt, bool)
                or not isinstance(dt, (int, float))
                or dt <= 0
            ):
                raise ValueError(
                    "A positive dt is required when "
                    "checking steering rate."
                )

    def evaluate_motion(
        self,
        u,
        v,
        r,
        previous_angles=None,
        dt=None,
        check_steering_rate=True
    ):
        """
        Evaluate body motion and wheel-level constraints.

        check_steering_rate:
            True  -> check steering rate using previous_angles and dt.
            False -> skip steering-rate checking only.

        Steering angle and wheel speed checks remain active
        in both cases.
        """

        self._validate_rate_options(
            previous_angles,
            dt,
            check_steering_rate
        )

        # Calculate wheel states.
        wheel_states = self.wheels.calculate_wheel_states(
            u=u,
            v=v,
            r=r,
            previous_angles=previous_angles,
            max_steering_angle=self.max_steering_angle
        )

        # Check steering angle.
        angle_check = self.constraints.check_steering_angle(
            wheel_states,
            self.max_steering_angle
        )

        # Check wheel angular speed.
        speed_check = self.constraints.check_wheel_speed(
            wheel_states,
            self.max_wheel_angular_speed
        )

        # Check steering rate only when explicitly requested.
        rate_check = None

        if (
            check_steering_rate
            and previous_angles is not None
        ):
            current_angles = {
                name: state["steering_angle"]
                for name, state in wheel_states.items()
            }

            rate_check = self.constraints.check_steering_rate(
                current_angles,
                previous_angles,
                self.max_steering_rate,
                dt
            )

        checks = {
            "steering_angle": angle_check,
            "wheel_speed": speed_check,
            "steering_rate": rate_check
        }

        feasible = all(
            result["feasible"]
            for result in checks.values()
            if result is not None
        )

        return {
            "feasible": feasible,
            "wheel_states": wheel_states,
            "checks": checks
        }

    def evaluate_zero_turn(
        self,
        yaw_rate,
        max_yaw_rate,
        previous_angles=None,
        dt=None,
        check_steering_rate=True
    ):
        """
        Evaluate zero-turn using wheel kinematics
        and actuator constraints.

        Parameters
        ----------
        yaw_rate : float
            Vehicle yaw rate (rad/s).
            Positive = CCW, negative = CW.

        max_yaw_rate : float
            Maximum absolute vehicle yaw rate (rad/s).

        previous_angles : dict, optional
            Previous FL, FR, RL, RR steering angles (rad).

        dt : float, optional
            Time interval for steering-rate validation (s).

        check_steering_rate : bool
            Whether steering-rate validation is enabled.

        Notes
        -----
        This function evaluates steady-state zero-turn feasibility.
        It does not model continuous steering transitions or
        motor acceleration.
        """

        self._validate_rate_options(
            previous_angles,
            dt,
            check_steering_rate
        )

        validator = ZeroTurnValidator(
            kinematics=self.zero_turn_kinematics,
            max_steering_angle=self.max_steering_angle,
            max_wheel_angular_speed=self.max_wheel_angular_speed,
            max_yaw_rate=max_yaw_rate
        )

        validation = validator.validate(
            yaw_rate=yaw_rate,
            previous_steering_angles=previous_angles
        )

        # Convert validated commands to the same wheel-state
        # structure used by evaluate_motion().
        wheel_states = {}

        for name, command in validation.wheel_commands.items():
            wheel_states[name] = {
                "steering_angle": command.steering_angle,
                "linear_speed": command.linear_speed,
                "angular_speed": command.angular_speed,
                "representation_reversed": (
                    command.representation_reversed
                )
            }

        # Steering angle constraint.
        angle_check = self.constraints.check_steering_angle(
            wheel_states,
            self.max_steering_angle
        )

        # Wheel speed constraint.
        speed_check = self.constraints.check_wheel_speed(
            wheel_states,
            self.max_wheel_angular_speed
        )

        # Steering rate constraint, when requested.
        rate_check = None

        if (
            check_steering_rate
            and previous_angles is not None
        ):
            current_angles = {
                name: state["steering_angle"]
                for name, state in wheel_states.items()
            }

            rate_check = self.constraints.check_steering_rate(
                current_angles,
                previous_angles,
                self.max_steering_rate,
                dt
            )

        # Vehicle yaw-rate constraint.
        yaw_violations = [
            violation
            for violation in validation.violations
            if violation == "VEHICLE_YAW_RATE_LIMIT_EXCEEDED"
        ]

        yaw_check = {
            "feasible": len(yaw_violations) == 0,
            "violations": yaw_violations
        }

        # Kinematic consistency constraint.
        kinematic_violations = [
            violation
            for violation in validation.violations
            if "KINEMATIC_INCONSISTENCY" in violation
        ]

        kinematic_check = {
            "feasible": len(kinematic_violations) == 0,
            "violations": kinematic_violations
        }

        checks = {
            "steering_angle": angle_check,
            "wheel_speed": speed_check,
            "steering_rate": rate_check,
            "yaw_rate": yaw_check,
            "kinematic_consistency": kinematic_check,
            "zero_turn_validator": {
                "feasible": validation.feasible,
                "violations": validation.violations
            }
        }

        feasible = all(
            result["feasible"]
            for result in checks.values()
            if result is not None
        )

        return {
            "feasible": feasible,
            "yaw_rate": yaw_rate,
            "wheel_states": wheel_states,
            "checks": checks,
            "violations": validation.violations
        }

    def update_pose(
        self,
        x,
        y,
        theta,
        u,
        v,
        r,
        dt
    ):

        return self.body.update_pose(
            x, y, theta, u, v, r, dt
        )
