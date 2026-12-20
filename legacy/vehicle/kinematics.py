
import math


class VehicleKinematics:
    """
    Idealized 3-DOF body-level kinematic model.

    Coordinate convention:
    - x, y : global position (m)
    - theta : yaw angle (rad)
    - u : longitudinal body velocity (m/s)
    - v : lateral body velocity (m/s)
    - r : yaw rate (rad/s)

    Positive v points to the vehicle's left.
    Positive r is counterclockwise.
    """

    @staticmethod
    def normalize_angle(theta):
        """Normalize angle to [-pi, pi)."""
        return (theta + math.pi) % (2 * math.pi) - math.pi

    @staticmethod
    def pose_derivative(theta, u, v, r):
        """
        Calculate global pose derivatives.

        Returns:
            x_dot, y_dot, theta_dot
        """

        x_dot = u * math.cos(theta) - v * math.sin(theta)
        y_dot = u * math.sin(theta) + v * math.cos(theta)
        theta_dot = r

        return x_dot, y_dot, theta_dot

    @staticmethod
    def update_pose(x, y, theta, u, v, r, dt):
        """
        Update vehicle pose using forward Euler integration.

        dt is the integration time step in seconds.
        """

        if dt <= 0:
            raise ValueError("dt must be greater than zero.")

        x_dot, y_dot, theta_dot = (
            VehicleKinematics.pose_derivative(
                theta, u, v, r
            )
        )

        x_next = x + x_dot * dt
        y_next = y + y_dot * dt

        theta_next = VehicleKinematics.normalize_angle(
            theta + theta_dot * dt
        )

        return x_next, y_next, theta_next
