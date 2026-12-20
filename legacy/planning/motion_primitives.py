
import math
from dataclasses import dataclass

from .state import VehicleState


@dataclass(frozen=True)
class MotionPrimitive:
    """
    Representasi satu gerakan kendaraan.

    speed:
        Besar kecepatan translasi body (m/s).

    duration:
        Durasi gerakan (s).

    angular_velocity:
        Kecepatan sudut yaw (rad/s).
        Digunakan oleh primitive zero-turn.

    slip_angle:
        Sudut arah kecepatan body terhadap heading (rad), 0..pi/2.
        Digunakan oleh primitive diagonal (in-phase 4WS): semua roda
        dibelokkan searah sehingga kendaraan bergeser menyamping
        tanpa mengubah heading.
    """

    name: str
    direction: str
    speed: float
    duration: float
    angular_velocity: float = 0.0
    slip_angle: float = 0.0

    def __post_init__(self):

        values = {
            "speed": self.speed,
            "duration": self.duration,
            "angular_velocity": self.angular_velocity,
            "slip_angle": self.slip_angle
        }

        for name, value in values.items():

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(
                    f"{name} must be finite and numeric."
                )

        if self.speed < 0:
            raise ValueError(
                "Speed cannot be negative."
            )

        if self.duration <= 0:
            raise ValueError(
                "Duration must be greater than zero."
            )

        if not 0.0 <= self.slip_angle <= math.pi / 2.0:
            raise ValueError(
                "Slip angle must be within [0, pi/2] rad."
            )

        if not isinstance(self.name, str) or not self.name:
            raise ValueError(
                "Primitive name must be a non-empty string."
            )

        if not isinstance(self.direction, str) or not self.direction:
            raise ValueError(
                "Primitive direction must be a non-empty string."
            )


class MotionPrimitiveGenerator:
    """
    Generate motion primitives and integrate their constant
    body-twist trajectories.

    Coordinate convention:

        x : forward
        y : left
        positive yaw : counterclockwise

    Supported primitives:

        forward
        reverse
        crab_left
        zero_turn_ccw
        zero_turn_cw
        crab_right
        diagonal_left_<deg>   (optional, in-phase 4WS)
        diagonal_right_<deg>  (optional, in-phase 4WS)

    The first five keep their original order so existing index-based
    callers are unaffected; new primitives are appended after them.
    """

    VALID_DIRECTIONS = {
        "forward",
        "reverse",
        "crab_left",
        "crab_right",
        "zero_turn_ccw",
        "zero_turn_cw",
        "diagonal_left",
        "diagonal_right"
    }

    def __init__(
        self,
        speed=0.5,
        duration=1.0,
        rotation_rate=math.radians(30),
        diagonal_angles=()
    ):
        """
        diagonal_angles:
            Slip angles (rad) for in-phase diagonal primitives, each
            strictly between 0 and pi/2. One left and one right
            primitive is created per angle. Empty (default) disables
            diagonal motion.
        """

        parameters = {
            "speed": speed,
            "duration": duration,
            "rotation_rate": rotation_rate
        }

        for name, value in parameters.items():

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(
                    f"{name} must be finite and numeric."
                )

        if speed <= 0:
            raise ValueError(
                "Speed must be greater than zero."
            )

        if duration <= 0:
            raise ValueError(
                "Duration must be greater than zero."
            )

        if rotation_rate <= 0:
            raise ValueError(
                "Rotation rate must be greater than zero."
            )

        angles = []

        for angle in diagonal_angles:

            if (
                isinstance(angle, bool)
                or not isinstance(angle, (int, float))
                or not math.isfinite(angle)
                or not 0.0 < angle < math.pi / 2.0
            ):
                raise ValueError(
                    "Each diagonal angle must be finite and "
                    "strictly between 0 and pi/2 rad."
                )

            angles.append(float(angle))

        self.speed = float(speed)
        self.duration = float(duration)
        self.rotation_rate = float(rotation_rate)
        self.diagonal_angles = tuple(angles)

        self.primitives = self._create_primitives()

    # ========================================================
    # CREATE MOTION PRIMITIVES
    # ========================================================

    def _create_primitives(self):

        primitives = [
            MotionPrimitive(
                name="forward",
                direction="forward",
                speed=self.speed,
                duration=self.duration
            ),

            MotionPrimitive(
                name="reverse",
                direction="reverse",
                speed=self.speed,
                duration=self.duration
            ),

            MotionPrimitive(
                name="crab_left",
                direction="crab_left",
                speed=self.speed,
                duration=self.duration
            ),

            MotionPrimitive(
                name="zero_turn_ccw",
                direction="zero_turn_ccw",
                speed=0.0,
                duration=self.duration,
                angular_velocity=self.rotation_rate
            ),

            MotionPrimitive(
                name="zero_turn_cw",
                direction="zero_turn_cw",
                speed=0.0,
                duration=self.duration,
                angular_velocity=-self.rotation_rate
            ),

            MotionPrimitive(
                name="crab_right",
                direction="crab_right",
                speed=self.speed,
                duration=self.duration
            )
        ]

        for angle in self.diagonal_angles:

            degrees = round(math.degrees(angle), 1)

            label = (
                str(int(degrees))
                if degrees.is_integer()
                else str(degrees).replace(".", "p")
            )

            for side in ("left", "right"):

                primitives.append(
                    MotionPrimitive(
                        name=f"diagonal_{side}_{label}",
                        direction=f"diagonal_{side}",
                        speed=self.speed,
                        duration=self.duration,
                        slip_angle=angle
                    )
                )

        return primitives

    # ========================================================
    # BODY VELOCITY
    # ========================================================

    @staticmethod
    def get_body_velocity(primitive):
        """
        Convert a primitive into constant body velocity.

        Returns:
            u : longitudinal velocity (m/s)
            v : lateral velocity (m/s)
            r : yaw rate (rad/s)

        The current translational primitives have zero yaw rate.
        Rotation is used only by zero-turn primitives.

        Diagonal (in-phase) primitives move at the primitive speed
        along slip_angle from the heading:
            u = speed * cos(slip_angle)
            v = +/- speed * sin(slip_angle)   (+ = left)
        """

        if primitive is None:
            raise ValueError(
                "Primitive cannot be None."
            )

        speed = primitive.speed
        direction = primitive.direction

        if direction == "forward":

            return speed, 0.0, 0.0

        elif direction == "reverse":

            return -speed, 0.0, 0.0

        elif direction == "crab_left":

            return 0.0, speed, 0.0

        elif direction == "crab_right":

            return 0.0, -speed, 0.0

        elif direction in (
            "diagonal_left",
            "diagonal_right"
        ):

            sign = 1.0 if direction == "diagonal_left" else -1.0

            slip = primitive.slip_angle

            return (
                speed * math.cos(slip),
                sign * speed * math.sin(slip),
                0.0
            )

        elif direction in (
            "zero_turn_ccw",
            "zero_turn_cw"
        ):

            return (
                0.0,
                0.0,
                primitive.angular_velocity
            )

        raise ValueError(
            f"Unknown motion primitive: {direction}"
        )

    # ========================================================
    # GENERATE STATE AT AN ARBITRARY TIME
    # ========================================================

    def generate_state_at_time(
        self,
        state,
        primitive,
        elapsed_time
    ):
        """
        Calculate vehicle pose at an arbitrary time during
        a constant body-twist motion primitive.

        Uses exact integration of:

            x_dot = u*cos(theta) - v*sin(theta)
            y_dot = u*sin(theta) + v*cos(theta)
            theta_dot = r

        Args:
            state:
                Initial VehicleState.

            primitive:
                MotionPrimitive.

            elapsed_time:
                Time from primitive start (s).

        Returns:
            VehicleState containing the sampled pose.
        """

        if not isinstance(state, VehicleState):
            raise TypeError(
                "state must be a VehicleState."
            )

        if (
            isinstance(elapsed_time, bool)
            or not isinstance(elapsed_time, (int, float))
            or not math.isfinite(elapsed_time)
        ):
            raise ValueError(
                "elapsed_time must be finite and numeric."
            )

        tolerance = 1e-12

        if (
            elapsed_time < -tolerance
            or elapsed_time > primitive.duration + tolerance
        ):
            raise ValueError(
                "elapsed_time must be within primitive duration."
            )

        # Clamp small floating-point boundary errors.
        t = min(
            max(float(elapsed_time), 0.0),
            primitive.duration
        )

        u, v, r = self.get_body_velocity(primitive)

        theta_0 = state.theta

        delta_theta = r * t

        theta_t = theta_0 + delta_theta

        if abs(r) < 1e-12:

            # Straight translation or stationary motion.
            dx = (
                u * math.cos(theta_0)
                - v * math.sin(theta_0)
            ) * t

            dy = (
                u * math.sin(theta_0)
                + v * math.cos(theta_0)
            ) * t

        else:

            # Exact constant-twist integration.
            #
            # The midpoint/sinc form reduces numerical
            # cancellation when angular displacement is small.

            half_delta = 0.5 * delta_theta

            if abs(half_delta) < 1e-8:

                sinc_value = (
                    1.0
                    - (half_delta ** 2) / 6.0
                )

            else:

                sinc_value = (
                    math.sin(half_delta) / half_delta
                )

            theta_mid = theta_0 + half_delta

            dx = (
                t
                * sinc_value
                * (
                    u * math.cos(theta_mid)
                    - v * math.sin(theta_mid)
                )
            )

            dy = (
                t
                * sinc_value
                * (
                    u * math.sin(theta_mid)
                    + v * math.cos(theta_mid)
                )
            )

        return VehicleState(
            x=state.x + dx,
            y=state.y + dy,
            theta=theta_t
        )

    # ========================================================
    # SAMPLE COMPLETE PRIMITIVE TRAJECTORY
    # ========================================================

    def sample_trajectory(
        self,
        state,
        primitive,
        number_of_steps
    ):
        """
        Sample the complete primitive trajectory.

        The returned list includes:

            1. Initial pose.
            2. All intermediate poses.
            3. Final pose.

        number_of_steps represents the number of time intervals.
        Therefore, the returned number of states is
        number_of_steps + 1.
        """

        if (
            isinstance(number_of_steps, bool)
            or not isinstance(number_of_steps, int)
            or number_of_steps <= 0
        ):
            raise ValueError(
                "number_of_steps must be a positive integer."
            )

        if not isinstance(state, VehicleState):
            raise TypeError(
                "state must be a VehicleState."
            )

        if primitive is None:
            raise ValueError(
                "Primitive cannot be None."
            )

        samples = []

        for index in range(number_of_steps + 1):

            ratio = index / number_of_steps

            elapsed_time = (
                ratio * primitive.duration
            )

            sample_state = self.generate_state_at_time(
                state=state,
                primitive=primitive,
                elapsed_time=elapsed_time
            )

            samples.append(sample_state)

        return samples

    # ========================================================
    # GENERATE SUCCESSOR
    # ========================================================

    def generate_successor(
        self,
        state,
        primitive
    ):
        """
        Generate the final state of a motion primitive.

        The endpoint is calculated through the same integration
        function used for intermediate trajectory samples.
        """

        return self.generate_state_at_time(
            state=state,
            primitive=primitive,
            elapsed_time=primitive.duration
        )

    # ========================================================
    # GENERATE ALL SUCCESSORS
    # ========================================================

    def generate_all_successors(self, state):
        """
        Generate all successor states and their primitives.
        """

        successors = []

        for primitive in self.primitives:

            successor = self.generate_successor(
                state=state,
                primitive=primitive
            )

            successors.append(
                (successor, primitive)
            )

        return successors
