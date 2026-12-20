
import math

from .state import VehicleState


class StateDiscretizer:
    """
    Discretize the vehicle state for Hybrid A*.

    State without steering configuration:
        (x_index, y_index, theta_index)

    State with steering configuration:
        (
            x_index,
            y_index,
            theta_index,
            FL_index,
            FR_index,
            RL_index,
            RR_index
        )

    Wheel order:
        FL, FR, RL, RR

    Steering angles are mechanical actuator angles.
    They are therefore discretized linearly, not cyclically.
    """

    def __init__(
        self,
        xy_resolution=0.2,
        theta_resolution=math.radians(15.0),
        steering_resolution=math.radians(10.0)
    ):
        self._validate_resolution(
            xy_resolution,
            "xy_resolution"
        )

        self._validate_resolution(
            theta_resolution,
            "theta_resolution"
        )

        self._validate_resolution(
            steering_resolution,
            "steering_resolution"
        )

        if theta_resolution >= 2.0 * math.pi:
            raise ValueError(
                "theta_resolution must be smaller than 2*pi."
            )

        self.xy_resolution = float(xy_resolution)
        self.theta_resolution = float(theta_resolution)
        self.steering_resolution = float(steering_resolution)

        self.theta_bins = max(
            1,
            round((2.0 * math.pi) / self.theta_resolution)
        )

    @staticmethod
    def _validate_resolution(value, name):
        if not isinstance(value, (int, float)):
            raise TypeError(f"{name} must be numeric.")

        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(
                f"{name} must be finite and greater than zero."
            )

    def discretize_position(self, x, y):
        """
        Convert world position [m] into grid indices.
        """
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError(
                "Position coordinates must be finite."
            )

        x_index = round(x / self.xy_resolution)
        y_index = round(y / self.xy_resolution)

        return x_index, y_index

    def discretize_orientation(self, theta):
        """
        Convert heading [rad] into a cyclic orientation index.
        """
        if not math.isfinite(theta):
            raise ValueError("Heading must be finite.")

        normalized_theta = (
            theta + math.pi
        ) % (2.0 * math.pi)

        theta_index = round(
            normalized_theta / self.theta_resolution
        )

        # Wrap the index to the valid cyclic range.
        theta_index %= self.theta_bins

        return theta_index

    def discretize_steering(self, steering_angles):
        """
        Convert four mechanical steering angles [rad]
        into four discrete indices.

        Steering angles are not normalized because the mechanical
        actuator positions are not periodic.
        """
        if steering_angles is None:
            return None

        if len(steering_angles) != 4:
            raise ValueError(
                "Exactly four steering angles are required."
            )

        steering_indices = []

        for angle in steering_angles:
            if not math.isfinite(angle):
                raise ValueError(
                    "Steering angles must be finite."
                )

            index = round(
                angle / self.steering_resolution
            )

            steering_indices.append(index)

        return tuple(steering_indices)

    def discretize(self, state):
        """
        Generate the discrete key of a VehicleState.

        Returns
        -------
        tuple
            Three indices if steering configuration is unknown.
            Seven indices if steering configuration is available.
        """
        if not isinstance(state, VehicleState):
            raise TypeError(
                "state must be an instance of VehicleState."
            )

        x_index, y_index = self.discretize_position(
            state.x,
            state.y
        )

        theta_index = self.discretize_orientation(
            state.theta
        )

        steering_indices = self.discretize_steering(
            state.steering_angles
        )

        if steering_indices is None:
            return (
                x_index,
                y_index,
                theta_index
            )

        return (
            x_index,
            y_index,
            theta_index,
            *steering_indices
        )

    def same_cell(self, state_a, state_b):
        """
        Check whether two states occupy the same spatial grid cell.

        This method compares only x and y indices.
        Orientation and steering configuration are not considered.
        """
        if not isinstance(state_a, VehicleState):
            raise TypeError("state_a must be a VehicleState.")

        if not isinstance(state_b, VehicleState):
            raise TypeError("state_b must be a VehicleState.")

        position_a = self.discretize_position(
            state_a.x,
            state_a.y
        )

        position_b = self.discretize_position(
            state_b.x,
            state_b.y
        )

        return position_a == position_b

    def same_state(self, state_a, state_b):
        """
        Check whether two states have identical discrete keys.

        Position, orientation, and steering configuration
        are considered when available.
        """
        return self.discretize(state_a) == self.discretize(state_b)

    def get_state_key(self, state):
        """
        Alias for discretize(), for clearer use in search algorithms.
        """
        return self.discretize(state)
