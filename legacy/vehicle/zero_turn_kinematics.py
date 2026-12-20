
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class WheelZeroTurnCommand:
    name: str
    x_position: float
    y_position: float
    vx: float
    vy: float
    steering_angle: float
    linear_speed: float
    angular_speed: float


class ZeroTurnKinematics:

    def __init__(self, wheelbase, track_width, wheel_radius):
        """
        Parameters
        ----------
        wheelbase : float
            Jarak sumbu roda depan dan belakang (m).

        track_width : float
            Jarak roda kiri dan kanan (m).

        wheel_radius : float
            Radius efektif roda (m).
        """

        if wheelbase <= 0:
            raise ValueError("Wheelbase harus positif.")

        if track_width <= 0:
            raise ValueError("Track width harus positif.")

        if wheel_radius <= 0:
            raise ValueError("Wheel radius harus positif.")

        self.wheelbase = wheelbase
        self.track_width = track_width
        self.wheel_radius = wheel_radius

        half_l = wheelbase / 2.0
        half_w = track_width / 2.0

        self.wheel_positions = {
            "FL": (half_l, half_w),
            "FR": (half_l, -half_w),
            "RL": (-half_l, half_w),
            "RR": (-half_l, -half_w)
        }

    def calculate(self, yaw_rate):
        """
        Menghitung kebutuhan gerak setiap roda
        untuk zero-turn rotation.

        yaw_rate:
            Kecepatan sudut kendaraan (rad/s).
            Positif = CCW.
            Negatif = CW.
        """

        if not math.isfinite(yaw_rate):
            raise ValueError("Yaw rate harus finite.")

        commands = {}

        for name, (x_i, y_i) in self.wheel_positions.items():

            # Kecepatan roda berdasarkan rigid-body kinematics.
            vx = -yaw_rate * y_i
            vy = yaw_rate * x_i

            linear_speed = math.hypot(vx, vy)

            if linear_speed < 1e-9:
                steering_angle = None
                angular_speed = 0.0

            else:
                steering_angle = math.atan2(vy, vx)
                angular_speed = linear_speed / self.wheel_radius

            commands[name] = WheelZeroTurnCommand(
                name=name,
                x_position=x_i,
                y_position=y_i,
                vx=vx,
                vy=vy,
                steering_angle=steering_angle,
                linear_speed=linear_speed,
                angular_speed=angular_speed
            )

        return commands

    @staticmethod
    def print_report(commands):
        print("\nZERO-TURN WHEEL KINEMATICS")
        print("=" * 78)

        print(
            f"{'Wheel':<8}"
            f"{'Steering (deg)':>18}"
            f"{'Linear (m/s)':>18}"
            f"{'Motor (rad/s)':>18}"
        )

        print("-" * 78)

        for name, command in commands.items():

            if command.steering_angle is None:
                steering_deg = "Undefined"
            else:
                steering_deg = (
                    f"{math.degrees(command.steering_angle):.2f}"
                )

            print(
                f"{name:<8}"
                f"{steering_deg:>18}"
                f"{command.linear_speed:>18.4f}"
                f"{command.angular_speed:>18.4f}"
            )

        print("=" * 78)
