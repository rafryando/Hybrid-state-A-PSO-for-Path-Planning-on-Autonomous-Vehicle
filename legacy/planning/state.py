
import math
from dataclasses import dataclass
from typing import Optional


WHEEL_NAMES = ("FL", "FR", "RL", "RR")


def normalize_angle(angle: float) -> float:
    """
    Normalize an angle to the interval [-pi, pi).

    Parameters
    ----------
    angle : float
        Angle in radians.

    Returns
    -------
    float
        Normalized angle in radians.
    """
    if not math.isfinite(angle):
        raise ValueError("Angle must be finite.")

    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class VehicleState:
    """
    Vehicle state for Hybrid A*.

    Coordinate convention:
        x     : world position along x-axis [m]
        y     : world position along y-axis [m]
        theta : vehicle heading [rad]

    Wheel order:
        FL : Front Left
        FR : Front Right
        RL : Rear Left
        RR : Rear Right

    steering_angles:
        Tuple containing the four mechanical steering angles [rad].

        None means that the steering configuration is unknown.
        It does NOT mean that all steering angles are zero.
    """

    x: float
    y: float
    theta: float

    steering_angles: Optional[
        tuple[float, float, float, float]
    ] = None

    def __post_init__(self):
        # Validate vehicle pose.
        if not math.isfinite(self.x):
            raise ValueError("Vehicle x-position must be finite.")

        if not math.isfinite(self.y):
            raise ValueError("Vehicle y-position must be finite.")

        if not math.isfinite(self.theta):
            raise ValueError("Vehicle heading must be finite.")

        # Normalize vehicle heading.
        object.__setattr__(
            self,
            "theta",
            normalize_angle(self.theta)
        )

        # Validate steering configuration when provided.
        if self.steering_angles is not None:

            if not isinstance(self.steering_angles, (tuple, list)):
                raise TypeError(
                    "steering_angles must be a tuple, list, or None."
                )

            if len(self.steering_angles) != 4:
                raise ValueError(
                    "steering_angles must contain exactly four values "
                    "in FL, FR, RL, RR order."
                )

            validated_angles = tuple(
                float(angle) for angle in self.steering_angles
            )

            if not all(math.isfinite(angle) for angle in validated_angles):
                raise ValueError(
                    "All steering angles must be finite."
                )

            # Keep steering angles as mechanical angles.
            # Do not normalize them because actuator limits are mechanical.
            object.__setattr__(
                self,
                "steering_angles",
                validated_angles
            )

    @property
    def has_steering_configuration(self) -> bool:
        """
        Return True if all four steering angles are available.
        """
        return self.steering_angles is not None

    @property
    def steering_dict(self) -> Optional[dict]:
        """
        Return steering configuration as a wheel-name dictionary.

        Returns None if steering configuration is unknown.
        """
        if self.steering_angles is None:
            return None

        return {
            wheel: angle
            for wheel, angle in zip(
                WHEEL_NAMES,
                self.steering_angles
            )
        }

    def distance_to(self, other: "VehicleState") -> float:
        """
        Calculate Euclidean distance between two vehicle positions.
        """
        return math.hypot(
            other.x - self.x,
            other.y - self.y
        )

    def orientation_difference(self, other: "VehicleState") -> float:
        """
        Calculate the absolute shortest angular difference [rad].
        """
        difference = normalize_angle(
            other.theta - self.theta
        )

        return abs(difference)

    def with_steering_angles(
        self,
        steering_angles: tuple[float, float, float, float]
    ) -> "VehicleState":
        """
        Return a new VehicleState with an updated steering configuration.

        The original state remains unchanged because this dataclass
        is frozen.
        """
        return VehicleState(
            x=self.x,
            y=self.y,
            theta=self.theta,
            steering_angles=steering_angles
        )
