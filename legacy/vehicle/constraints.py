
import math


class VehicleConstraints:
    """
    Feasibility checker for 4WID-4WIS vehicle.

    Units:
    - Steering angle: rad
    - Steering rate: rad/s
    - Wheel angular speed: rad/s
    """

    @staticmethod
    def check_steering_angle(
        wheel_states,
        max_steering_angle
    ):

        if max_steering_angle < 0:
            raise ValueError(
                "Maximum steering angle cannot be negative."
            )

        violations = []

        for wheel, state in wheel_states.items():

            angle = state["steering_angle"]

            # None means wheel is stationary
            if angle is None:
                continue

            if abs(angle) > max_steering_angle + 1e-9:
                violations.append(
                    f"{wheel}: steering angle exceeded"
                )

        return {
            "feasible": len(violations) == 0,
            "violations": violations
        }

    @staticmethod
    def check_wheel_speed(
        wheel_states,
        max_wheel_angular_speed
    ):

        if max_wheel_angular_speed < 0:
            raise ValueError(
                "Maximum wheel speed cannot be negative."
            )

        violations = []

        for wheel, state in wheel_states.items():

            speed = abs(state["angular_speed"])

            if speed > max_wheel_angular_speed + 1e-9:
                violations.append(
                    f"{wheel}: wheel speed exceeded"
                )

        return {
            "feasible": len(violations) == 0,
            "violations": violations
        }

    @staticmethod
    def check_steering_rate(
        current_angles,
        previous_angles,
        max_steering_rate,
        dt
    ):

        if dt <= 0:
            raise ValueError("dt must be positive.")

        if max_steering_rate < 0:
            raise ValueError(
                "Maximum steering rate cannot be negative."
            )

        violations = []

        for wheel, current in current_angles.items():

            previous = previous_angles[wheel]

            # Skip rate calculation if either angle is undefined
            if current is None or previous is None:
                continue

            angle_difference = math.atan2(
                math.sin(current - previous),
                math.cos(current - previous)
            )

            steering_rate = abs(
                angle_difference / dt
            )

            if steering_rate > max_steering_rate + 1e-9:
                violations.append(
                    f"{wheel}: steering rate exceeded"
                )

        return {
            "feasible": len(violations) == 0,
            "violations": violations
        }
