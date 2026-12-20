
import math


class WheelKinematics:
    """
    Wheel-level kinematic model for 4WID-4WIS.

    Coordinate convention:
    x : forward
    y : left
    positive yaw : counterclockwise

    Wheel order: FL, FR, RL, RR

    Wheel linear and angular speeds are signed.
    Steering angle is expressed in radians.
    """

    def __init__(self, wheelbase, track_width, wheel_radius):

        if wheelbase <= 0:
            raise ValueError("Wheelbase must be positive.")

        if track_width <= 0:
            raise ValueError("Track width must be positive.")

        if wheel_radius <= 0:
            raise ValueError("Wheel radius must be positive.")

        self.L = wheelbase
        self.W = track_width
        self.R = wheel_radius

        self.wheel_positions = {
            "FL": (self.L / 2, self.W / 2),
            "FR": (self.L / 2, -self.W / 2),
            "RL": (-self.L / 2, self.W / 2),
            "RR": (-self.L / 2, -self.W / 2)
        }

    @staticmethod
    def normalize_angle(angle):
        return (
            angle + math.pi
        ) % (2 * math.pi) - math.pi

    @staticmethod
    def angle_difference(target, current):
        return math.atan2(
            math.sin(target - current),
            math.cos(target - current)
        )

    def select_steering_representation(
        self,
        vx,
        vy,
        previous_angle=None,
        max_steering_angle=None
    ):
        """
        Select equivalent steering representation.

        Returns:
            steering_angle, signed_linear_speed
        """

        magnitude = math.hypot(vx, vy)

        if magnitude < 1e-9:
            return previous_angle, 0.0

        raw_angle = math.atan2(vy, vx)

        candidates = [
            (self.normalize_angle(raw_angle), magnitude),
            (
                self.normalize_angle(raw_angle + math.pi),
                -magnitude
            )
        ]

        if max_steering_angle is not None:
            feasible_candidates = [
                candidate
                for candidate in candidates
                if abs(candidate[0]) <=
                max_steering_angle + 1e-9
            ]
        else:
            feasible_candidates = candidates

        pool = (
            feasible_candidates
            if feasible_candidates
            else candidates
        )

        if previous_angle is not None:

            selected = min(
                pool,
                key=lambda item: abs(
                    self.angle_difference(
                        item[0], previous_angle
                    )
                )
            )

        else:

            selected = min(
                pool,
                key=lambda item: abs(item[0])
            )

        return selected

    def calculate_wheel_states(
        self,
        u,
        v,
        r,
        previous_angles=None,
        max_steering_angle=None
    ):

        results = {}

        for name, (x_i, y_i) in self.wheel_positions.items():

            # Velocity at wheel location
            vx = u - r * y_i
            vy = v + r * x_i

            previous_angle = None

            if previous_angles is not None:
                previous_angle = previous_angles.get(name)

            steering_angle, signed_speed = (
                self.select_steering_representation(
                    vx,
                    vy,
                    previous_angle,
                    max_steering_angle
                )
            )

            angular_speed = signed_speed / self.R

            results[name] = {
                "vx": vx,
                "vy": vy,
                "steering_angle": steering_angle,
                "linear_speed": signed_speed,
                "speed_magnitude": abs(signed_speed),
                "angular_speed": angular_speed
            }

        return results
