
import math
from dataclasses import dataclass

from .zero_turn_kinematics import ZeroTurnKinematics


@dataclass(frozen=True)
class ValidatedWheelCommand:
    name: str
    steering_angle: float
    linear_speed: float
    angular_speed: float
    original_steering_angle: float
    representation_reversed: bool


@dataclass
class ZeroTurnValidationResult:
    feasible: bool
    yaw_rate: float
    wheel_commands: dict
    violations: list


class ZeroTurnValidator:

    def __init__(
        self,
        kinematics,
        max_steering_angle,
        max_wheel_angular_speed,
        max_yaw_rate
    ):
        """
        Parameters
        ----------
        kinematics:
            Instance ZeroTurnKinematics.

        max_steering_angle:
            Batas absolut steering per roda (rad).

        max_wheel_angular_speed:
            Batas absolut kecepatan motor roda (rad/s).

        max_yaw_rate:
            Batas absolut yaw rate kendaraan (rad/s).
        """

        if not isinstance(kinematics, ZeroTurnKinematics):
            raise TypeError("Kinematics harus ZeroTurnKinematics.")

        limits = {
            "max_steering_angle": max_steering_angle,
            "max_wheel_angular_speed": max_wheel_angular_speed,
            "max_yaw_rate": max_yaw_rate
        }

        for name, value in limits.items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} harus finite dan positif.")

        self.kinematics = kinematics
        self.max_steering_angle = max_steering_angle
        self.max_wheel_angular_speed = max_wheel_angular_speed
        self.max_yaw_rate = max_yaw_rate

    def _select_steering_representation(
        self,
        original_angle,
        linear_speed,
        previous_angle=None
    ):
        """
        Memilih representasi steering ekuivalen:

            delta + k*pi

        Jika k ganjil, arah kecepatan roda dibalik.
        """

        candidates = []

        for k in range(-2, 3):

            angle = original_angle + k * math.pi

            if abs(angle) > self.max_steering_angle + 1e-9:
                continue

            reversed_direction = (k % 2 != 0)

            signed_speed = (
                -linear_speed
                if reversed_direction
                else linear_speed
            )

            if previous_angle is None:
                score = abs(angle)
            else:
                score = abs(angle - previous_angle)

            candidates.append((
                score,
                angle,
                signed_speed,
                reversed_direction
            ))

        if not candidates:
            return None

        candidates.sort(key=lambda item: item[0])

        _, angle, signed_speed, reversed_direction = candidates[0]

        return angle, signed_speed, reversed_direction

    def validate(
        self,
        yaw_rate,
        previous_steering_angles=None
    ):
        """
        Memvalidasi zero-turn berdasarkan batas kinematika.

        previous_steering_angles:
            Dictionary opsional:
            {"FL": angle, "FR": angle, "RL": angle, "RR": angle}

            Semua sudut menggunakan radian.
        """

        if not math.isfinite(yaw_rate):
            raise ValueError("Yaw rate harus finite.")

        if previous_steering_angles is not None:
            required = {"FL", "FR", "RL", "RR"}

            if set(previous_steering_angles) != required:
                raise ValueError(
                    "Previous steering angles harus memiliki "
                    "FL, FR, RL, dan RR."
                )

            if not all(
                math.isfinite(value)
                for value in previous_steering_angles.values()
            ):
                raise ValueError(
                    "Previous steering angles harus finite."
                )

        raw_commands = self.kinematics.calculate(yaw_rate)

        violations = []
        validated_commands = {}

        if abs(yaw_rate) > self.max_yaw_rate + 1e-9:
            violations.append(
                "VEHICLE_YAW_RATE_LIMIT_EXCEEDED"
            )

        for name, command in raw_commands.items():

            if command.linear_speed == 0:
                validated_commands[name] = ValidatedWheelCommand(
                    name=name,
                    steering_angle=0.0,
                    linear_speed=0.0,
                    angular_speed=0.0,
                    original_steering_angle=0.0,
                    representation_reversed=False
                )
                continue

            previous_angle = (
                None
                if previous_steering_angles is None
                else previous_steering_angles[name]
            )

            selected = self._select_steering_representation(
                command.steering_angle,
                command.linear_speed,
                previous_angle
            )

            if selected is None:
                violations.append(
                    f"{name}_STEERING_LIMIT_EXCEEDED"
                )
                continue

            angle, signed_speed, reversed_direction = selected

            signed_angular_speed = (
                signed_speed / self.kinematics.wheel_radius
            )

            if (
                abs(signed_angular_speed)
                > self.max_wheel_angular_speed + 1e-9
            ):
                violations.append(
                    f"{name}_WHEEL_SPEED_LIMIT_EXCEEDED"
                )

            # Memeriksa apakah representasi terpilih
            # tetap menghasilkan vektor kecepatan yang benar.
            reconstructed_vx = signed_speed * math.cos(angle)
            reconstructed_vy = signed_speed * math.sin(angle)

            if not (
                math.isclose(
                    reconstructed_vx,
                    command.vx,
                    abs_tol=1e-8
                )
                and math.isclose(
                    reconstructed_vy,
                    command.vy,
                    abs_tol=1e-8
                )
            ):
                violations.append(
                    f"{name}_KINEMATIC_INCONSISTENCY"
                )

            validated_commands[name] = ValidatedWheelCommand(
                name=name,
                steering_angle=angle,
                linear_speed=signed_speed,
                angular_speed=signed_angular_speed,
                original_steering_angle=command.steering_angle,
                representation_reversed=reversed_direction
            )

        feasible = (
            len(violations) == 0
            and len(validated_commands) == 4
        )

        return ZeroTurnValidationResult(
            feasible=feasible,
            yaw_rate=yaw_rate,
            wheel_commands=validated_commands,
            violations=violations
        )

    @staticmethod
    def print_report(result):

        print("\nZERO-TURN VALIDATION REPORT")
        print("=" * 85)

        print(f"Yaw rate: {result.yaw_rate:.4f} rad/s")
        print(f"Feasible : {result.feasible}")

        print("-" * 85)

        print(
            f"{'Wheel':<8}"
            f"{'Steering (deg)':>18}"
            f"{'Motor (rad/s)':>18}"
            f"{'Reversed':>14}"
        )

        print("-" * 85)

        for name, command in result.wheel_commands.items():

            print(
                f"{name:<8}"
                f"{math.degrees(command.steering_angle):>18.2f}"
                f"{command.angular_speed:>18.4f}"
                f"{str(command.representation_reversed):>14}"
            )

        if result.violations:
            print("\nViolations:")

            for violation in result.violations:
                print(f"- {violation}")

        else:
            print("\nNo kinematic limit violations.")

        print("=" * 85)
