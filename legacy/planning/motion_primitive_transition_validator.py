
import math


class MotionPrimitiveTransitionValidator:
    """
    Validate steering transitions between two motion primitives.

    Initial assumption:
    - The vehicle must be stationary while steering configuration changes.
    - Steering angles are expressed in radians.
    - Steering transition is evaluated independently for FL, FR, RL, RR.
    - This validates the required transition time, not the detailed
      actuator dynamics or steering trajectory.
    """

    WHEEL_NAMES = ("FL", "FR", "RL", "RR")

    def __init__(
        self,
        max_steering_angle,
        max_steering_rate,
        require_vehicle_stopped=True,
        tolerance=1e-9
    ):
        values = {
            "max_steering_angle": max_steering_angle,
            "max_steering_rate": max_steering_rate,
            "tolerance": tolerance
        }

        for name, value in values.items():
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite.")

        if max_steering_angle <= 0:
            raise ValueError("max_steering_angle must be positive.")

        if max_steering_rate <= 0:
            raise ValueError("max_steering_rate must be positive.")

        if tolerance < 0:
            raise ValueError("tolerance cannot be negative.")

        if not isinstance(require_vehicle_stopped, bool):
            raise ValueError(
                "require_vehicle_stopped must be a boolean."
            )

        self.max_steering_angle = float(max_steering_angle)
        self.max_steering_rate = float(max_steering_rate)
        self.require_vehicle_stopped = require_vehicle_stopped
        self.tolerance = float(tolerance)

    @classmethod
    def extract_steering_angles(cls, wheel_states):
        """
        Extract steering angles from a wheel_states dictionary.

        Accepted formats for each wheel:
        1. {"FL": {"steering_angle": value}, ...}
        2. {"FL": object_with_steering_angle_attribute, ...}
        3. {"FL": numeric_angle, ...}

        Returns:
            Dictionary containing FL, FR, RL, RR angles in radians.
        """

        if not isinstance(wheel_states, dict):
            raise ValueError("wheel_states must be a dictionary.")

        angles = {}

        for wheel in cls.WHEEL_NAMES:
            if wheel not in wheel_states:
                raise ValueError(
                    f"Missing wheel state: {wheel}"
                )

            state = wheel_states[wheel]

            if isinstance(state, dict):
                if "steering_angle" not in state:
                    raise ValueError(
                        f"Missing steering_angle for wheel {wheel}."
                    )
                angle = state["steering_angle"]

            elif hasattr(state, "steering_angle"):
                angle = state.steering_angle

            else:
                angle = state

            if not isinstance(angle, (int, float)):
                raise ValueError(
                    f"Invalid steering angle for wheel {wheel}."
                )

            if not math.isfinite(angle):
                raise ValueError(
                    f"Non-finite steering angle for wheel {wheel}."
                )

            angles[wheel] = float(angle)

        return angles

    def validate(
        self,
        previous_angles,
        next_angles,
        transition_time,
        vehicle_stopped=True
    ):
        """
        Validate a transition between two steering configurations.

        Args:
            previous_angles: Previous steering angles in radians.
            next_angles: Target steering angles in radians.
            transition_time: Available transition time in seconds.
            vehicle_stopped: Whether the vehicle is stationary.

        Returns:
            Dictionary containing feasibility and diagnostic information.
        """

        if not isinstance(transition_time, (int, float)):
            raise ValueError("transition_time must be numeric.")

        if not math.isfinite(transition_time):
            raise ValueError("transition_time must be finite.")

        if transition_time <= 0:
            raise ValueError("transition_time must be positive.")

        if not isinstance(vehicle_stopped, bool):
            raise ValueError("vehicle_stopped must be a boolean.")

        previous = self.extract_steering_angles(previous_angles)
        target = self.extract_steering_angles(next_angles)

        wheel_results = {}
        violations = []

        max_required_time = 0.0

        for wheel in self.WHEEL_NAMES:
            previous_angle = previous[wheel]
            target_angle = target[wheel]

            angle_valid = (
                abs(previous_angle)
                <= self.max_steering_angle + self.tolerance
                and
                abs(target_angle)
                <= self.max_steering_angle + self.tolerance
            )

            angle_change = abs(target_angle - previous_angle)

            required_time = (
                angle_change / self.max_steering_rate
            )

            max_required_time = max(
                max_required_time,
                required_time
            )

            rate_valid = (
                required_time
                <= transition_time + self.tolerance
            )

            wheel_feasible = angle_valid and rate_valid

            wheel_results[wheel] = {
                "previous_angle": previous_angle,
                "target_angle": target_angle,
                "angle_change": angle_change,
                "required_time": required_time,
                "angle_valid": angle_valid,
                "rate_valid": rate_valid,
                "feasible": wheel_feasible
            }

            if not angle_valid:
                violations.append(
                    f"{wheel}: steering angle limit exceeded"
                )

            if not rate_valid:
                violations.append(
                    f"{wheel}: steering rate limit exceeded"
                )

        stationary_valid = (
            not self.require_vehicle_stopped
            or vehicle_stopped
        )

        if not stationary_valid:
            violations.append(
                "Vehicle must stop before steering transition"
            )

        feasible = (
            all(
                result["feasible"]
                for result in wheel_results.values()
            )
            and stationary_valid
        )

        return {
            "feasible": feasible,
            "transition_time": float(transition_time),
            "minimum_required_time": max_required_time,
            "vehicle_stopped": vehicle_stopped,
            "stationary_valid": stationary_valid,
            "wheel_results": wheel_results,
            "violations": violations
        }
