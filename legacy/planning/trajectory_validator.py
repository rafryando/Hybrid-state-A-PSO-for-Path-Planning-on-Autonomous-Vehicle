
import math

from .state import VehicleState
from .trajectory_builder import Trajectory, TrajectoryPoint


class TrajectoryValidator:
    """
    Validate a time-parameterized 4WID-4WIS vehicle trajectory.

    Validation categories:

    1. Timestamp validity.
    2. Motion phase validity.
    3. Pose and kinematic consistency.
    4. Translational and yaw-rate limits.
    5. Steering angle and steering-rate limits.
    6. Wheel-level actuator constraints.
    7. Vehicle footprint collision checking.
    8. Velocity discontinuity diagnostics.

    Important:
        This validator does not establish full dynamic feasibility.
        Acceleration, braking, tire dynamics, and jerk constraints
        require additional models and measured vehicle parameters.

    Velocity convention:

        vx    : longitudinal body velocity (m/s)
        vy    : lateral body velocity (m/s)
        omega : yaw rate (rad/s)
    """

    ZERO_TOLERANCE = 1e-9

    WHEEL_NAMES = ("FL", "FR", "RL", "RR")

    DIAGNOSTIC_ONLY_CHECKS = {
        "velocity_continuity"
    }

    # ========================================================
    # INITIALIZATION
    # ========================================================

    def __init__(
        self,
        vehicle_model,
        max_translational_speed,
        max_yaw_rate,
        collision_checker=None,
        collision_check_step=0.05,
        pose_tolerance=1e-6,
        steering_tolerance=1e-6,
        velocity_tolerance=1e-9
    ):

        if vehicle_model is None:
            raise ValueError(
                "VehicleModel is required."
            )

        numeric_parameters = {
            "max_translational_speed": max_translational_speed,
            "max_yaw_rate": max_yaw_rate,
            "collision_check_step": collision_check_step,
            "pose_tolerance": pose_tolerance,
            "steering_tolerance": steering_tolerance,
            "velocity_tolerance": velocity_tolerance
        }

        for name, value in numeric_parameters.items():

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(
                    f"{name} must be finite and numeric."
                )

        if max_translational_speed <= 0:
            raise ValueError(
                "Maximum translational speed must be positive."
            )

        if max_yaw_rate <= 0:
            raise ValueError(
                "Maximum yaw rate must be positive."
            )

        if collision_check_step <= 0:
            raise ValueError(
                "Collision check step must be positive."
            )

        if pose_tolerance < 0:
            raise ValueError(
                "Pose tolerance cannot be negative."
            )

        if steering_tolerance < 0:
            raise ValueError(
                "Steering tolerance cannot be negative."
            )

        if velocity_tolerance < 0:
            raise ValueError(
                "Velocity tolerance cannot be negative."
            )

        required_attributes = (
            "evaluate_motion",
            "evaluate_zero_turn",
            "max_steering_angle",
            "max_steering_rate",
            "max_wheel_angular_speed"
        )

        for attribute in required_attributes:

            if not hasattr(vehicle_model, attribute):
                raise TypeError(
                    "Invalid VehicleModel: missing "
                    f"attribute '{attribute}'."
                )

        if not callable(vehicle_model.evaluate_motion):
            raise TypeError(
                "VehicleModel.evaluate_motion() must be callable."
            )

        if not callable(vehicle_model.evaluate_zero_turn):
            raise TypeError(
                "VehicleModel.evaluate_zero_turn() must be callable."
            )

        self.vehicle_model = vehicle_model

        self.max_translational_speed = float(
            max_translational_speed
        )

        self.max_yaw_rate = float(
            max_yaw_rate
        )

        self.collision_checker = collision_checker

        self.collision_check_step = float(
            collision_check_step
        )

        self.pose_tolerance = float(
            pose_tolerance
        )

        self.steering_tolerance = float(
            steering_tolerance
        )

        self.velocity_tolerance = float(
            velocity_tolerance
        )

    # ========================================================
    # CONSTANT BODY-TWIST INTEGRATION
    # ========================================================

    @staticmethod
    def integrate_constant_twist(
        state,
        vx,
        vy,
        omega,
        elapsed_time
    ):
        """
        Integrate a constant body twist from a VehicleState.

        Uses exact constant-twist integration.

        Returns:
            VehicleState
        """

        if not isinstance(state, VehicleState):
            raise TypeError(
                "state must be a VehicleState."
            )

        values = (
            vx,
            vy,
            omega,
            elapsed_time
        )

        if not all(
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and math.isfinite(value)
            for value in values
        ):
            raise ValueError(
                "Twist and elapsed time must be finite numbers."
            )

        if elapsed_time < 0:
            raise ValueError(
                "Elapsed time cannot be negative."
            )

        theta_0 = state.theta

        delta_theta = omega * elapsed_time

        theta_1 = theta_0 + delta_theta

        if abs(omega) < 1e-12:

            dx = (
                vx * math.cos(theta_0)
                - vy * math.sin(theta_0)
            ) * elapsed_time

            dy = (
                vx * math.sin(theta_0)
                + vy * math.cos(theta_0)
            ) * elapsed_time

        else:

            half_delta = 0.5 * delta_theta

            if abs(half_delta) < 1e-8:

                sinc_value = (
                    1.0
                    - half_delta ** 2 / 6.0
                )

            else:

                sinc_value = (
                    math.sin(half_delta) / half_delta
                )

            theta_mid = theta_0 + half_delta

            dx = (
                elapsed_time
                * sinc_value
                * (
                    vx * math.cos(theta_mid)
                    - vy * math.sin(theta_mid)
                )
            )

            dy = (
                elapsed_time
                * sinc_value
                * (
                    vx * math.sin(theta_mid)
                    + vy * math.cos(theta_mid)
                )
            )

        return VehicleState(
            x=state.x + dx,
            y=state.y + dy,
            theta=theta_1
        )

    # ========================================================
    # REPORT HELPERS
    # ========================================================

    @staticmethod
    def make_check(
        feasible,
        violations=None,
        evaluated=True,
        **details
    ):
        """
        Create a consistent validation result.

        evaluated:
            True  -> validation was performed.
            False -> validation was not performed.

        feasible:
            True  -> passed.
            False -> failed.
            None  -> no feasibility conclusion is available.
        """

        result = {
            "evaluated": bool(evaluated),
            "feasible": (
                None
                if feasible is None
                else bool(feasible)
            ),
            "violations": (
                list(violations)
                if violations is not None
                else []
            )
        }

        result.update(details)

        return result

    @classmethod
    def merge_violations(cls, checks):
        """
        Collect actual validation failures.

        Diagnostic-only checks are excluded.
        Unevaluated checks are also excluded.
        """

        violations = []

        for check_name, result in checks.items():

            if check_name in cls.DIAGNOSTIC_ONLY_CHECKS:
                continue

            if not result.get("evaluated", True):
                continue

            if result.get("feasible") is not False:
                continue

            for violation in result.get(
                "violations",
                []
            ):

                violations.append(
                    f"{check_name}: {violation}"
                )

        return violations

    # ========================================================
    # INPUT VALIDATION
    # ========================================================

    def validate_input(self, trajectory):

        if not isinstance(trajectory, Trajectory):
            raise TypeError(
                "trajectory must be a Trajectory object."
            )

        points = trajectory.points

        if not isinstance(points, (tuple, list)):
            raise TypeError(
                "trajectory.points must be a tuple or list "
                "of TrajectoryPoint objects."
            )

        if len(points) == 0:
            raise ValueError(
                "Trajectory cannot be empty."
            )

        for index, point in enumerate(points):

            if not isinstance(point, TrajectoryPoint):
                raise TypeError(
                    f"Trajectory point {index} must be "
                    "a TrajectoryPoint object."
                )

        return True

    # ========================================================
    # TIMESTAMP VALIDATION
    # ========================================================

    def validate_timestamps(self, points):

        violations = []

        intervals = []

        for index, point in enumerate(points):

            if (
                isinstance(point.t, bool)
                or not isinstance(point.t, (int, float))
                or not math.isfinite(point.t)
            ):

                violations.append(
                    f"Invalid timestamp at index {index}."
                )

        for index in range(1, len(points)):

            dt = (
                points[index].t
                - points[index - 1].t
            )

            if dt <= 0:

                violations.append(
                    f"Timestamp is not strictly increasing "
                    f"between samples {index - 1} and {index}."
                )

            else:

                intervals.append(dt)

        return self.make_check(
            feasible=len(violations) == 0,
            violations=violations,
            minimum_interval=(
                min(intervals)
                if intervals
                else None
            ),
            maximum_interval=(
                max(intervals)
                if intervals
                else None
            )
        )

    # ========================================================
    # BODY VELOCITY LIMITS
    # ========================================================

    def validate_velocity_limits(self, points):

        violations = []

        maximum_translational_speed = 0.0

        maximum_absolute_yaw_rate = 0.0

        for index, point in enumerate(points):

            translational_speed = math.hypot(
                point.vx,
                point.vy
            )

            absolute_yaw_rate = abs(
                point.omega
            )

            maximum_translational_speed = max(
                maximum_translational_speed,
                translational_speed
            )

            maximum_absolute_yaw_rate = max(
                maximum_absolute_yaw_rate,
                absolute_yaw_rate
            )

            if (
                translational_speed
                > self.max_translational_speed
                + self.ZERO_TOLERANCE
            ):

                violations.append(
                    f"Sample {index}: translational speed "
                    f"{translational_speed:.6f} m/s exceeds "
                    f"{self.max_translational_speed:.6f} m/s."
                )

            if (
                absolute_yaw_rate
                > self.max_yaw_rate
                + self.ZERO_TOLERANCE
            ):

                violations.append(
                    f"Sample {index}: yaw rate "
                    f"{absolute_yaw_rate:.6f} rad/s exceeds "
                    f"{self.max_yaw_rate:.6f} rad/s."
                )

        return self.make_check(
            feasible=len(violations) == 0,
            violations=violations,
            maximum_translational_speed=(
                maximum_translational_speed
            ),
            maximum_absolute_yaw_rate=(
                maximum_absolute_yaw_rate
            )
        )

    # ========================================================
    # STEERING ANGLE VALIDATION
    # ========================================================

    def validate_steering_angles(self, points):

        violations = []

        maximum_angle = (
            self.vehicle_model.max_steering_angle
        )

        for index, point in enumerate(points):

            angles = point.steering_angles

            if angles is None:

                violations.append(
                    f"Sample {index}: steering configuration is missing."
                )

                continue

            if (
                not isinstance(angles, (tuple, list))
                or len(angles) != 4
            ):

                violations.append(
                    f"Sample {index}: steering configuration "
                    "must contain four angles."
                )

                continue

            for wheel_index, wheel in enumerate(
                self.WHEEL_NAMES
            ):

                angle = angles[wheel_index]

                if (
                    isinstance(angle, bool)
                    or not isinstance(angle, (int, float))
                    or not math.isfinite(angle)
                ):

                    violations.append(
                        f"Sample {index}, {wheel}: "
                        "steering angle is invalid."
                    )

                    continue

                if (
                    abs(angle)
                    > maximum_angle + self.steering_tolerance
                ):

                    violations.append(
                        f"Sample {index}, {wheel}: steering angle "
                        f"{math.degrees(angle):.3f} deg exceeds "
                        f"{math.degrees(maximum_angle):.3f} deg."
                    )

        return self.make_check(
            feasible=len(violations) == 0,
            violations=violations
        )

    # ========================================================
    # STEERING RATE VALIDATION
    # ========================================================

    def validate_steering_rates(self, points):

        violations = []

        maximum_rate = (
            self.vehicle_model.max_steering_rate
        )

        for index in range(1, len(points)):

            previous = points[index - 1]

            current = points[index]

            dt = current.t - previous.t

            if dt <= 0:
                continue

            previous_angles = previous.steering_angles

            current_angles = current.steering_angles

            if (
                previous_angles is None
                or current_angles is None
                or len(previous_angles) != 4
                or len(current_angles) != 4
            ):

                continue

            for wheel_index, wheel in enumerate(
                self.WHEEL_NAMES
            ):

                angle_change = abs(
                    current_angles[wheel_index]
                    - previous_angles[wheel_index]
                )

                steering_rate = (
                    angle_change / dt
                )

                if (
                    steering_rate
                    > maximum_rate + self.steering_tolerance
                ):

                    violations.append(
                        f"Samples {index - 1}-{index}, {wheel}: "
                        f"steering rate "
                        f"{math.degrees(steering_rate):.3f} deg/s "
                        f"exceeds "
                        f"{math.degrees(maximum_rate):.3f} deg/s."
                    )

        return self.make_check(
            feasible=len(violations) == 0,
            violations=violations
        )

    # ========================================================
    # PHASE VALIDATION
    # ========================================================

    def validate_phases(self, points):

        violations = []

        supported_phases = {
            "initial",
            "motion",
            "steering_transition"
        }

        for index, point in enumerate(points):

            if point.phase not in supported_phases:

                violations.append(
                    f"Sample {index}: unsupported phase "
                    f"'{point.phase}'."
                )

            if point.phase == "motion":

                if not point.primitive_name:

                    violations.append(
                        f"Sample {index}: motion phase "
                        "has no primitive name."
                    )

            if point.phase == "steering_transition":

                if (
                    abs(point.vx) > self.ZERO_TOLERANCE
                    or abs(point.vy) > self.ZERO_TOLERANCE
                    or abs(point.omega) > self.ZERO_TOLERANCE
                ):

                    violations.append(
                        f"Sample {index}: vehicle must remain "
                        "stationary during steering transition."
                    )

        return self.make_check(
            feasible=len(violations) == 0,
            violations=violations
        )

    # ========================================================
    # KINEMATIC CONSISTENCY
    # ========================================================

    def validate_kinematic_consistency(self, points):

        violations = []

        maximum_position_error = 0.0

        maximum_orientation_error = 0.0

        for index in range(1, len(points)):

            previous = points[index - 1]

            current = points[index]

            dt = current.t - previous.t

            if dt <= 0:
                continue

            initial_state = VehicleState(
                x=previous.x,
                y=previous.y,
                theta=previous.theta
            )

            # The destination sample defines the constant body
            # twist over the interval ending at that sample.
            expected_state = self.integrate_constant_twist(
                state=initial_state,
                vx=current.vx,
                vy=current.vy,
                omega=current.omega,
                elapsed_time=dt
            )

            actual_state = VehicleState(
                x=current.x,
                y=current.y,
                theta=current.theta
            )

            position_error = (
                expected_state.distance_to(actual_state)
            )

            orientation_error = (
                expected_state.orientation_difference(
                    actual_state
                )
            )

            maximum_position_error = max(
                maximum_position_error,
                position_error
            )

            maximum_orientation_error = max(
                maximum_orientation_error,
                orientation_error
            )

            if position_error > self.pose_tolerance:

                violations.append(
                    f"Samples {index - 1}-{index}: "
                    f"position integration error "
                    f"{position_error:.9g} m."
                )

            if orientation_error > self.pose_tolerance:

                violations.append(
                    f"Samples {index - 1}-{index}: "
                    f"orientation integration error "
                    f"{orientation_error:.9g} rad."
                )

        return self.make_check(
            feasible=len(violations) == 0,
            violations=violations,
            maximum_position_error=maximum_position_error,
            maximum_orientation_error=maximum_orientation_error
        )

    # ========================================================
    # VEHICLE WHEEL-LEVEL VALIDATION
    # ========================================================

    def validate_wheel_constraints(self, points):

        violations = []

        maximum_wheel_speed = 0.0

        maximum_wheel_limit = (
            self.vehicle_model.max_wheel_angular_speed
        )

        for index, point in enumerate(points):

            if point.phase == "steering_transition":
                continue

            if (
                point.steering_angles is None
                or len(point.steering_angles) != 4
            ):

                violations.append(
                    f"Sample {index}: cannot validate wheel "
                    "constraints without four steering angles."
                )

                continue

            twist_is_zero = (
                abs(point.vx) <= self.ZERO_TOLERANCE
                and abs(point.vy) <= self.ZERO_TOLERANCE
                and abs(point.omega) <= self.ZERO_TOLERANCE
            )

            if twist_is_zero:
                continue

            previous_angles = {
                wheel: point.steering_angles[i]
                for i, wheel in enumerate(self.WHEEL_NAMES)
            }

            try:

                # Zero-turn uses its dedicated four-wheel
                # kinematic validation method.

                if (
                    abs(point.vx) <= self.ZERO_TOLERANCE
                    and abs(point.vy) <= self.ZERO_TOLERANCE
                    and abs(point.omega) > self.ZERO_TOLERANCE
                ):

                    evaluation = (
                        self.vehicle_model.evaluate_zero_turn(
                            yaw_rate=point.omega,
                            max_yaw_rate=self.max_yaw_rate,
                            previous_angles=previous_angles,
                            dt=None,
                            check_steering_rate=False
                        )
                    )

                else:

                    evaluation = (
                        self.vehicle_model.evaluate_motion(
                            u=point.vx,
                            v=point.vy,
                            r=point.omega,
                            previous_angles=previous_angles,
                            dt=None,
                            check_steering_rate=False
                        )
                    )

            except (ValueError, TypeError, KeyError) as error:

                violations.append(
                    f"Sample {index}: wheel evaluation failed: {error}"
                )

                continue

            if not evaluation.get("feasible", False):

                violations.append(
                    f"Sample {index}: VehicleModel reports "
                    "infeasible wheel motion."
                )

            wheel_states = evaluation.get(
                "wheel_states",
                {}
            )

            if (
                not isinstance(wheel_states, dict)
                or set(wheel_states.keys()) != set(self.WHEEL_NAMES)
            ):

                violations.append(
                    f"Sample {index}: incomplete wheel-state output."
                )

                continue

            for wheel_index, wheel in enumerate(
                self.WHEEL_NAMES
            ):

                wheel_state = wheel_states[wheel]

                wheel_speed = wheel_state.get(
                    "angular_speed"
                )

                wheel_angle = wheel_state.get(
                    "steering_angle"
                )

                if (
                    isinstance(wheel_speed, bool)
                    or not isinstance(wheel_speed, (int, float))
                    or not math.isfinite(wheel_speed)
                ):

                    violations.append(
                        f"Sample {index}, {wheel}: invalid "
                        "wheel angular speed."
                    )

                    continue

                maximum_wheel_speed = max(
                    maximum_wheel_speed,
                    abs(wheel_speed)
                )

                if (
                    abs(wheel_speed)
                    > maximum_wheel_limit + self.ZERO_TOLERANCE
                ):

                    violations.append(
                        f"Sample {index}, {wheel}: wheel speed "
                        f"{abs(wheel_speed):.6f} rad/s exceeds "
                        f"{maximum_wheel_limit:.6f} rad/s."
                    )

                if wheel_angle is not None:

                    if (
                        isinstance(wheel_angle, bool)
                        or not isinstance(wheel_angle, (int, float))
                        or not math.isfinite(wheel_angle)
                    ):

                        violations.append(
                            f"Sample {index}, {wheel}: "
                            "invalid steering representation."
                        )

                    elif (
                        abs(
                            wheel_angle
                            - point.steering_angles[wheel_index]
                        )
                        > self.steering_tolerance
                    ):

                        violations.append(
                            f"Sample {index}, {wheel}: "
                            "wheel-model steering angle does not "
                            "match trajectory steering angle."
                        )

        return self.make_check(
            feasible=len(violations) == 0,
            violations=violations,
            maximum_wheel_angular_speed=maximum_wheel_speed,
            maximum_allowed_wheel_angular_speed=maximum_wheel_limit
        )

    # ========================================================
    # FOOTPRINT COLLISION VALIDATION
    # ========================================================

    def validate_collisions(self, points):
        """
        Validate stored trajectory poses and intermediate
        poses between consecutive trajectory samples.

        If collision_checker is unavailable, collision checking
        is explicitly reported as not evaluated.
        """

        if self.collision_checker is None:

            return self.make_check(
                evaluated=False,
                feasible=None,
                violations=[
                    "Collision checker was not provided."
                ],
                checked_poses=0
            )

        violations = []

        footprint_radius = math.hypot(
            self.collision_checker.half_length,
            self.collision_checker.half_width
        )

        checked_poses = 0

        # ----------------------------------------------------
        # CHECK ALL STORED SAMPLES
        # ----------------------------------------------------

        for index, point in enumerate(points):

            collision = (
                self.collision_checker.is_pose_collision(
                    point.x,
                    point.y,
                    point.theta
                )
            )

            checked_poses += 1

            if collision:

                violations.append(
                    f"Sample {index}: vehicle footprint "
                    "intersects occupied, unknown, or out-of-map area."
                )

        # ----------------------------------------------------
        # CHECK BETWEEN STORED SAMPLES
        # ----------------------------------------------------

        for index in range(1, len(points)):

            previous = points[index - 1]

            current = points[index]

            dt = current.t - previous.t

            if dt <= 0:
                continue

            translational_speed = math.hypot(
                current.vx,
                current.vy
            )

            maximum_point_speed = (
                translational_speed
                + abs(current.omega) * footprint_radius
            )

            number_of_steps = max(
                1,
                math.ceil(
                    maximum_point_speed
                    * dt
                    / self.collision_check_step
                )
            )

            initial_state = VehicleState(
                x=previous.x,
                y=previous.y,
                theta=previous.theta
            )

            for sample_index in range(1, number_of_steps):

                elapsed_time = (
                    dt * sample_index / number_of_steps
                )

                interpolated_state = (
                    self.integrate_constant_twist(
                        state=initial_state,
                        vx=current.vx,
                        vy=current.vy,
                        omega=current.omega,
                        elapsed_time=elapsed_time
                    )
                )

                checked_poses += 1

                collision = (
                    self.collision_checker.is_pose_collision(
                        interpolated_state.x,
                        interpolated_state.y,
                        interpolated_state.theta
                    )
                )

                if collision:

                    violations.append(
                        f"Segment {index - 1}-{index}: "
                        "intermediate footprint collision detected."
                    )

                    break

        return self.make_check(
            evaluated=True,
            feasible=len(violations) == 0,
            violations=violations,
            checked_poses=checked_poses
        )

    # ========================================================
    # VELOCITY CONTINUITY DIAGNOSTICS
    # ========================================================

    def validate_velocity_continuity(self, trajectory):
        """
        Report velocity discontinuities.

        This is diagnostic information, not a hard kinematic
        feasibility constraint in the current model.
        """

        discontinuities = list(
            trajectory.velocity_discontinuities
        )

        return self.make_check(
            evaluated=True,
            feasible=len(discontinuities) == 0,
            violations=(
                [
                    "Trajectory contains velocity discontinuities."
                ]
                if discontinuities
                else []
            ),
            discontinuity_count=len(discontinuities),
            details=discontinuities,
            status="DIAGNOSTIC_ONLY"
        )

    # ========================================================
    # COMPLETE VALIDATION
    # ========================================================

    def validate(self, trajectory):
        """
        Execute all trajectory validation procedures.

        Returns:

            valid:
                All mandatory checks that were performed passed.

            fully_validated:
                True only if the trajectory passed and
                collision checking was actually performed.

            kinematically_feasible:
                Body-level and wheel-level constraints passed.

            collision_free:
                True, False, or None if not evaluated.

            dynamic_feasibility_status:
                NOT_ESTABLISHED.

            checks:
                Individual validation results.

            violations:
                Actual validation failures.

            diagnostics:
                Non-fatal diagnostic information.

            metrics:
                Summary metrics.

        This validator does not certify complete dynamic feasibility.
        """

        self.validate_input(trajectory)

        points = trajectory.points

        # ----------------------------------------------------
        # INDIVIDUAL VALIDATION PROCEDURES
        # ----------------------------------------------------

        checks = {

            "timestamps": self.validate_timestamps(
                points
            ),

            "phases": self.validate_phases(
                points
            ),

            "velocity_limits": self.validate_velocity_limits(
                points
            ),

            "steering_angles": self.validate_steering_angles(
                points
            ),

            "steering_rates": self.validate_steering_rates(
                points
            ),

            "kinematic_consistency": (
                self.validate_kinematic_consistency(
                    points
                )
            ),

            "wheel_constraints": (
                self.validate_wheel_constraints(
                    points
                )
            ),

            "collision_free": self.validate_collisions(
                points
            ),

            "velocity_continuity": (
                self.validate_velocity_continuity(
                    trajectory
                )
            )
        }

        # ----------------------------------------------------
        # KINEMATIC FEASIBILITY
        # ----------------------------------------------------

        kinematic_check_names = (
            "velocity_limits",
            "steering_angles",
            "steering_rates",
            "kinematic_consistency",
            "wheel_constraints"
        )

        kinematically_feasible = all(
            checks[name]["feasible"] is True
            for name in kinematic_check_names
        )

        # ----------------------------------------------------
        # COLLISION STATUS
        # ----------------------------------------------------

        collision_evaluated = (
            checks["collision_free"]["evaluated"]
        )

        collision_free = (
            checks["collision_free"]["feasible"]
            if collision_evaluated
            else None
        )

        # ----------------------------------------------------
        # VALIDITY OF ALL APPLICABLE CHECKS
        # ----------------------------------------------------

        mandatory_check_names = (
            "timestamps",
            "phases",
            "velocity_limits",
            "steering_angles",
            "steering_rates",
            "kinematic_consistency",
            "wheel_constraints"
        )

        valid = all(
            checks[name]["feasible"] is True
            for name in mandatory_check_names
        )

        # Collision is mandatory when a checker is provided.

        if collision_evaluated:

            valid = (
                valid
                and collision_free is True
            )

        # A missing collision checker does not produce
        # a false collision result. It means full validation
        # has not been established.

        fully_validated = (
            valid
            and collision_evaluated
        )

        # ----------------------------------------------------
        # DYNAMIC FEASIBILITY STATUS
        # ----------------------------------------------------

        # Acceleration, braking, jerk, tire dynamics, and
        # actuator dynamics have not been fully modeled.

        dynamic_feasibility_status = (
            "NOT_ESTABLISHED"
        )

        # ----------------------------------------------------
        # COLLECT ACTUAL VIOLATIONS
        # ----------------------------------------------------

        violations = self.merge_violations(
            checks
        )

        # ----------------------------------------------------
        # COLLECT NON-FATAL DIAGNOSTICS
        # ----------------------------------------------------

        diagnostics = (
            checks["velocity_continuity"]["details"]
        )

        # ----------------------------------------------------
        # SUMMARY METRICS
        # ----------------------------------------------------

        metrics = {

            "sample_count": len(points),

            "trajectory_duration": trajectory.duration,

            "motion_duration": trajectory.motion_duration,

            "steering_transition_duration": (
                trajectory.steering_transition_duration
            ),

            "maximum_translational_speed": (
                checks["velocity_limits"][
                    "maximum_translational_speed"
                ]
            ),

            "maximum_absolute_yaw_rate": (
                checks["velocity_limits"][
                    "maximum_absolute_yaw_rate"
                ]
            ),

            "maximum_wheel_angular_speed": (
                checks["wheel_constraints"][
                    "maximum_wheel_angular_speed"
                ]
            ),

            "maximum_position_integration_error": (
                checks["kinematic_consistency"][
                    "maximum_position_error"
                ]
            ),

            "maximum_orientation_integration_error": (
                checks["kinematic_consistency"][
                    "maximum_orientation_error"
                ]
            ),

            "collision_checked_poses": (
                checks["collision_free"]["checked_poses"]
            )
        }

        # ----------------------------------------------------
        # FINAL RESULT
        # ----------------------------------------------------

        return {

            "valid": valid,

            "fully_validated": fully_validated,

            "kinematically_feasible": (
                kinematically_feasible
            ),

            "collision_free": collision_free,

            "collision_evaluated": collision_evaluated,

            "dynamic_feasibility_status": (
                dynamic_feasibility_status
            ),

            "has_velocity_discontinuities": (
                checks["velocity_continuity"][
                    "discontinuity_count"
                ] > 0
            ),

            "checks": checks,

            "violations": violations,

            "diagnostics": diagnostics,

            "metrics": metrics
        }
