
import math
from dataclasses import dataclass
from typing import Optional

from .state import VehicleState
from .node import HybridAStarNode


# ============================================================
# TRAJECTORY POINT
# ============================================================

@dataclass(frozen=True)
class TrajectoryPoint:
    """
    One time-parameterized vehicle reference point.

    Primary output:

        (x, y, theta, t, vx, vy, omega)

    Additional metadata:

        steering_angles
        primitive_name
        phase

    Velocity convention:
        vx    : longitudinal body velocity (m/s)
        vy    : lateral body velocity (m/s)
        omega : yaw rate (rad/s)
    """

    x: float
    y: float
    theta: float
    t: float

    vx: float
    vy: float
    omega: float

    steering_angles: Optional[
        tuple[float, float, float, float]
    ] = None

    primitive_name: Optional[str] = None

    phase: str = "motion"

    def __post_init__(self):

        values = {
            "x": self.x,
            "y": self.y,
            "theta": self.theta,
            "t": self.t,
            "vx": self.vx,
            "vy": self.vy,
            "omega": self.omega
        }

        for name, value in values.items():

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(
                    f"Trajectory {name} must be finite and numeric."
                )

        if self.t < 0:
            raise ValueError(
                "Trajectory timestamp cannot be negative."
            )

        if self.steering_angles is not None:

            if len(self.steering_angles) != 4:
                raise ValueError(
                    "steering_angles must contain four values."
                )

            validated = tuple(
                float(angle)
                for angle in self.steering_angles
            )

            if not all(
                math.isfinite(angle)
                for angle in validated
            ):
                raise ValueError(
                    "Steering angles must be finite."
                )

            object.__setattr__(
                self,
                "steering_angles",
                validated
            )

    # --------------------------------------------------------
    # REQUIRED TRAJECTORY FORMAT
    # --------------------------------------------------------

    def to_tuple(self):
        """
        Return the seven primary trajectory variables.

        Order:
            x, y, theta, t, vx, vy, omega
        """

        return (
            self.x,
            self.y,
            self.theta,
            self.t,
            self.vx,
            self.vy,
            self.omega
        )

    def to_dict(self):
        """
        Return trajectory variables and metadata.
        """

        return {
            "x": self.x,
            "y": self.y,
            "theta": self.theta,
            "t": self.t,
            "vx": self.vx,
            "vy": self.vy,
            "omega": self.omega,
            "steering_angles": self.steering_angles,
            "primitive_name": self.primitive_name,
            "phase": self.phase
        }


# ============================================================
# TRAJECTORY RESULT
# ============================================================

@dataclass(frozen=True)
class Trajectory:
    """
    Complete time-parameterized trajectory.

    Attributes:
        points:
            Ordered trajectory samples.

        motion_duration:
            Total duration of motion primitives (s).

        steering_transition_duration:
            Total duration of steering transitions (s).

        velocity_discontinuities:
            Detected changes in body velocity that do not
            yet have an acceleration profile.
    """

    points: tuple[TrajectoryPoint, ...]

    motion_duration: float

    steering_transition_duration: float

    velocity_discontinuities: tuple[dict, ...]

    @property
    def duration(self):
        """
        Total trajectory duration (s).
        """

        if not self.points:
            return 0.0

        return (
            self.points[-1].t
            - self.points[0].t
        )

    @property
    def sample_count(self):
        return len(self.points)

    @property
    def has_velocity_discontinuities(self):
        return len(self.velocity_discontinuities) > 0

    @property
    def requires_acceleration_profile(self):
        """
        True if velocity discontinuities were detected.

        This is a diagnostic flag, not a complete
        dynamic-feasibility analysis.
        """

        return self.has_velocity_discontinuities

    def to_tuples(self):
        """
        Convert trajectory to the required seven-variable format.
        """

        return [
            point.to_tuple()
            for point in self.points
        ]

    def to_dicts(self):
        """
        Convert trajectory samples to dictionaries.
        """

        return [
            point.to_dict()
            for point in self.points
        ]

    def get_summary(self):

        return {
            "sample_count": self.sample_count,
            "motion_duration": self.motion_duration,
            "steering_transition_duration": (
                self.steering_transition_duration
            ),
            "total_duration": self.duration,
            "has_velocity_discontinuities": (
                self.has_velocity_discontinuities
            ),
            "requires_acceleration_profile": (
                self.requires_acceleration_profile
            )
        }


# ============================================================
# TRAJECTORY BUILDER
# ============================================================

class TrajectoryBuilder:
    """
    Convert a Hybrid A* node sequence into a
    time-parameterized vehicle trajectory.

    The builder:

    1. Reconstructs each motion primitive.
    2. Validates primitive kinematics.
    3. Validates steering transitions.
    4. Interpolates steering configurations during transitions.
    5. Samples primitive trajectories in time.
    6. Generates body-frame velocity references.
    7. Detects velocity discontinuities.

    Assumptions:

    - Motion primitives use constant body twist.
    - Steering transitions occur while the vehicle is stopped.
    - Steering angles interpolate linearly during transitions.
    - Vehicle acceleration and braking profiles are not modeled.

    Therefore, this module produces an initial trajectory
    reference, not yet a dynamically optimized final trajectory.
    """

    WHEEL_NAMES = ("FL", "FR", "RL", "RR")

    ZERO_TWIST = (0.0, 0.0, 0.0)

    # ========================================================
    # INITIALIZATION
    # ========================================================

    def __init__(
        self,
        motion_generator,
        sequence_validator,
        steering_transition_time,
        sample_period=0.1,
        pose_tolerance=1e-7,
        steering_tolerance=1e-7,
        velocity_tolerance=1e-9
    ):

        if motion_generator is None:
            raise ValueError(
                "Motion generator is required."
            )

        if sequence_validator is None:
            raise ValueError(
                "Sequence validator is required."
            )

        required_methods = (
            "generate_successor",
            "generate_state_at_time",
            "get_body_velocity"
        )

        for method_name in required_methods:

            if not callable(
                getattr(motion_generator, method_name, None)
            ):
                raise TypeError(
                    "Motion generator must provide "
                    f"{method_name}()."
                )

        if not callable(
            getattr(
                sequence_validator,
                "validate_sequence",
                None
            )
        ):
            raise TypeError(
                "Sequence validator must provide "
                "validate_sequence()."
            )

        parameters = {
            "steering_transition_time": steering_transition_time,
            "sample_period": sample_period,
            "pose_tolerance": pose_tolerance,
            "steering_tolerance": steering_tolerance,
            "velocity_tolerance": velocity_tolerance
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

        if steering_transition_time <= 0:
            raise ValueError(
                "Steering transition time must be positive."
            )

        if sample_period <= 0:
            raise ValueError(
                "Sample period must be positive."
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

        self.motion_generator = motion_generator

        self.sequence_validator = sequence_validator

        # Maximum available steering transition time.
        self.steering_transition_time = float(
            steering_transition_time
        )

        # Maximum time interval between generated samples.
        self.sample_period = float(sample_period)

        self.pose_tolerance = float(pose_tolerance)

        self.steering_tolerance = float(
            steering_tolerance
        )

        self.velocity_tolerance = float(
            velocity_tolerance
        )

    # ========================================================
    # INPUT VALIDATION
    # ========================================================

    @staticmethod
    def validate_initial_twist(initial_twist):
        """
        Validate initial body velocity.

        Format:
            (vx, vy, omega)
        """

        if not isinstance(initial_twist, (tuple, list)):
            raise ValueError(
                "initial_twist must be a tuple or list."
            )

        if len(initial_twist) != 3:
            raise ValueError(
                "initial_twist must contain three values."
            )

        values = []

        for value in initial_twist:

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(
                    "Initial body twist must be finite and numeric."
                )

            values.append(float(value))

        return tuple(values)

    @classmethod
    def validate_path(cls, path):
        """
        Validate the Hybrid A* path structure.
        """

        if not isinstance(path, (list, tuple)):
            raise ValueError(
                "Path must be a list or tuple."
            )

        if len(path) == 0:
            raise ValueError(
                "Path cannot be empty."
            )

        for index, node in enumerate(path):

            if not isinstance(node, HybridAStarNode):
                raise TypeError(
                    f"Path element {index} must be a HybridAStarNode."
                )

            if not isinstance(node.state, VehicleState):
                raise TypeError(
                    f"Path node {index} has an invalid state."
                )

        if not path[0].state.has_steering_configuration:
            raise ValueError(
                "Initial node must contain four steering angles."
            )

        return True

    # ========================================================
    # STEERING CONFIGURATION
    # ========================================================

    @classmethod
    def steering_tuple(cls, angles):
        """
        Convert a steering dictionary into FL, FR, RL, RR tuple.
        """

        if not isinstance(angles, dict):
            raise ValueError(
                "Steering configuration must be a dictionary."
            )

        if set(angles.keys()) != set(cls.WHEEL_NAMES):
            raise ValueError(
                "Steering configuration must contain "
                "FL, FR, RL, RR."
            )

        result = []

        for wheel in cls.WHEEL_NAMES:

            angle = angles[wheel]

            if (
                isinstance(angle, bool)
                or not isinstance(angle, (int, float))
                or not math.isfinite(angle)
            ):
                raise ValueError(
                    f"Invalid steering angle for {wheel}."
                )

            result.append(float(angle))

        return tuple(result)

    def validate_steering_result(
        self,
        sequence_result,
        destination_state
    ):
        """
        Compare validator output with steering angles
        stored in the destination Hybrid A* node.
        """

        if not destination_state.has_steering_configuration:
            raise ValueError(
                "Destination node has no steering configuration."
            )

        if not sequence_result.get("feasible", False):

            raise ValueError(
                "Motion primitive sequence is infeasible: "
                f"{sequence_result.get('violations', [])}"
            )

        final_angles = sequence_result.get(
            "final_steering_angles"
        )

        expected = self.steering_tuple(final_angles)

        actual = destination_state.steering_angles

        for wheel_index, wheel in enumerate(self.WHEEL_NAMES):

            if abs(
                expected[wheel_index] - actual[wheel_index]
            ) > self.steering_tolerance:

                raise ValueError(
                    "Steering configuration mismatch at "
                    f"wheel {wheel}."
                )

        return expected

    # ========================================================
    # POSE CONSISTENCY
    # ========================================================

    def validate_primitive_endpoint(
        self,
        start_state,
        end_state,
        primitive
    ):
        """
        Verify that a primitive generates the supplied
        destination node pose.
        """

        expected_state = (
            self.motion_generator.generate_successor(
                start_state,
                primitive
            )
        )

        position_error = (
            expected_state.distance_to(end_state)
        )

        orientation_error = (
            expected_state.orientation_difference(
                end_state
            )
        )

        if position_error > self.pose_tolerance:

            raise ValueError(
                "Primitive endpoint position mismatch. "
                f"Error: {position_error:.9g} m."
            )

        if orientation_error > self.pose_tolerance:

            raise ValueError(
                "Primitive endpoint orientation mismatch. "
                f"Error: {orientation_error:.9g} rad."
            )

        return True

    # ========================================================
    # VELOCITY DISCONTINUITY DETECTION
    # ========================================================

    def velocity_changed(
        self,
        first_twist,
        second_twist
    ):
        return any(
            abs(a - b) > self.velocity_tolerance
            for a, b in zip(
                first_twist,
                second_twist
            )
        )

    def record_velocity_discontinuity(
        self,
        diagnostics,
        timestamp,
        previous_twist,
        next_twist,
        reason
    ):
        """
        Record a velocity change without an explicit
        acceleration profile.
        """

        if not self.velocity_changed(
            previous_twist,
            next_twist
        ):
            return

        diagnostics.append({
            "time": float(timestamp),
            "previous_twist": tuple(previous_twist),
            "next_twist": tuple(next_twist),
            "reason": reason
        })

    # ========================================================
    # STEERING TRANSITION SAMPLING
    # ========================================================

    def append_steering_transition(
        self,
        points,
        start_state,
        previous_angles,
        target_angles,
        transition_duration,
        start_time,
        primitive_name
    ):
        """
        Generate stationary trajectory points while
        the steering configuration changes linearly.

        The minimum required transition time is supplied
        by MotionPrimitiveSequenceValidator.

        Every wheel interpolates between its initial and
        target angle over the same total transition interval.
        """

        if transition_duration <= 0:
            return 0

        number_of_steps = max(
            1,
            math.ceil(
                transition_duration / self.sample_period
            )
        )

        for index in range(1, number_of_steps + 1):

            ratio = index / number_of_steps

            timestamp = (
                start_time
                + ratio * transition_duration
            )

            interpolated_angles = tuple(
                previous_angles[i]
                + ratio * (
                    target_angles[i] - previous_angles[i]
                )
                for i in range(4)
            )

            point = TrajectoryPoint(
                x=start_state.x,
                y=start_state.y,
                theta=start_state.theta,
                t=timestamp,
                vx=0.0,
                vy=0.0,
                omega=0.0,
                steering_angles=interpolated_angles,
                primitive_name=primitive_name,
                phase="steering_transition"
            )

            points.append(point)

        return number_of_steps

    # ========================================================
    # MOTION PRIMITIVE SAMPLING
    # ========================================================

    def append_motion_primitive(
        self,
        points,
        start_state,
        primitive,
        steering_angles,
        start_time
    ):
        """
        Generate time-parameterized samples for one
        constant-body-twist motion primitive.
        """

        number_of_steps = max(
            1,
            math.ceil(
                primitive.duration / self.sample_period
            )
        )

        vx, vy, omega = (
            self.motion_generator.get_body_velocity(
                primitive
            )
        )

        for index in range(1, number_of_steps + 1):

            ratio = index / number_of_steps

            elapsed_time = (
                ratio * primitive.duration
            )

            timestamp = (
                start_time + elapsed_time
            )

            state = (
                self.motion_generator.generate_state_at_time(
                    state=start_state,
                    primitive=primitive,
                    elapsed_time=elapsed_time
                )
            )

            point = TrajectoryPoint(
                x=state.x,
                y=state.y,
                theta=state.theta,
                t=timestamp,
                vx=vx,
                vy=vy,
                omega=omega,
                steering_angles=steering_angles,
                primitive_name=primitive.name,
                phase="motion"
            )

            points.append(point)

        return number_of_steps

    # ========================================================
    # BUILD TRAJECTORY
    # ========================================================

    def build(
        self,
        path,
        initial_twist=(0.0, 0.0, 0.0)
    ):
        """
        Convert a Hybrid A* path into a time-parameterized
        trajectory.

        Args:
            path:
                Ordered list of HybridAStarNode objects.

            initial_twist:
                Initial body velocity:
                (vx, vy, omega).

                Default assumes that the vehicle starts stationary.

        Returns:
            Trajectory object.

        Important:
            Velocity changes are recorded as diagnostics.
            No acceleration or braking profile is generated.
        """

        self.validate_path(path)

        initial_twist = self.validate_initial_twist(
            initial_twist
        )

        # ----------------------------------------------------
        # INITIAL STATE
        # ----------------------------------------------------

        initial_state = path[0].state

        current_steering = self.steering_tuple(
            initial_state.steering_dict
        )

        current_twist = initial_twist

        current_time = 0.0

        total_motion_duration = 0.0

        total_steering_duration = 0.0

        points = []

        diagnostics = []

        # ----------------------------------------------------
        # INITIAL TRAJECTORY POINT
        # ----------------------------------------------------

        points.append(
            TrajectoryPoint(
                x=initial_state.x,
                y=initial_state.y,
                theta=initial_state.theta,
                t=0.0,
                vx=initial_twist[0],
                vy=initial_twist[1],
                omega=initial_twist[2],
                steering_angles=current_steering,
                primitive_name=None,
                phase="initial"
            )
        )

        # ----------------------------------------------------
        # SINGLE NODE PATH
        # ----------------------------------------------------

        if len(path) == 1:

            return Trajectory(
                points=tuple(points),
                motion_duration=0.0,
                steering_transition_duration=0.0,
                velocity_discontinuities=tuple()
            )

        # ====================================================
        # PROCESS EACH PATH SEGMENT
        # ====================================================

        for index in range(1, len(path)):

            previous_node = path[index - 1]

            current_node = path[index]

            start_state = previous_node.state

            end_state = current_node.state

            primitive = current_node.primitive

            # ------------------------------------------------
            # MOTION PRIMITIVE VALIDATION
            # ------------------------------------------------

            if primitive is None:

                raise ValueError(
                    f"Path node {index} has no motion primitive."
                )

            self.validate_primitive_endpoint(
                start_state,
                end_state,
                primitive
            )

            if not start_state.has_steering_configuration:

                raise ValueError(
                    f"Path node {index - 1} has no steering configuration."
                )

            previous_angles = self.steering_tuple(
                start_state.steering_dict
            )

            # ------------------------------------------------
            # KINEMATIC AND STEERING VALIDATION
            # ------------------------------------------------

            sequence_result = (
                self.sequence_validator.validate_sequence(
                    primitives=[primitive],
                    initial_steering_angles=(
                        start_state.steering_dict
                    ),
                    transition_time=self.steering_transition_time,
                    vehicle_stopped=True
                )
            )

            target_angles = self.validate_steering_result(
                sequence_result,
                end_state
            )

            # ------------------------------------------------
            # DETERMINE MINIMUM STEERING TRANSITION TIME
            # ------------------------------------------------

            transition_results = (
                sequence_result.get(
                    "transition_results",
                    []
                )
            )

            if len(transition_results) != 1:

                raise ValueError(
                    "Invalid steering transition validation result."
                )

            transition_duration = float(
                transition_results[0][
                    "minimum_required_time"
                ]
            )

            if (
                not math.isfinite(transition_duration)
                or transition_duration < 0
            ):

                raise ValueError(
                    "Invalid required steering transition time."
                )

            # The validator must ensure this duration
            # does not exceed the available transition time.
            if (
                transition_duration
                > self.steering_transition_time + 1e-9
            ):

                raise ValueError(
                    "Required steering transition time exceeds "
                    "the configured available transition time."
                )

            # ------------------------------------------------
            # STEERING TRANSITION PHASE
            # ------------------------------------------------

            if transition_duration > 1e-12:

                # The current vehicle velocity must become zero
                # before the steering configuration is changed.
                #
                # Deceleration is not modeled here, so this
                # velocity discontinuity is explicitly recorded.

                self.record_velocity_discontinuity(
                    diagnostics=diagnostics,
                    timestamp=current_time,
                    previous_twist=current_twist,
                    next_twist=self.ZERO_TWIST,
                    reason=(
                        "Vehicle stop required before "
                        "steering transition; braking profile "
                        "not modeled."
                    )
                )

                # Generate stationary steering-transition samples.

                self.append_steering_transition(
                    points=points,
                    start_state=start_state,
                    previous_angles=previous_angles,
                    target_angles=target_angles,
                    transition_duration=transition_duration,
                    start_time=current_time,
                    primitive_name=primitive.name
                )

                current_time += transition_duration

                total_steering_duration += transition_duration

                current_twist = self.ZERO_TWIST

                current_steering = target_angles

            # ------------------------------------------------
            # MOTION START VELOCITY
            # ------------------------------------------------

            primitive_twist = (
                self.motion_generator.get_body_velocity(
                    primitive
                )
            )

            self.record_velocity_discontinuity(
                diagnostics=diagnostics,
                timestamp=current_time,
                previous_twist=current_twist,
                next_twist=primitive_twist,
                reason=(
                    "Primitive velocity change without "
                    "an explicit acceleration profile."
                )
            )

            # ------------------------------------------------
            # MOTION PRIMITIVE SAMPLES
            # ------------------------------------------------

            self.append_motion_primitive(
                points=points,
                start_state=start_state,
                primitive=primitive,
                steering_angles=target_angles,
                start_time=current_time
            )

            current_time += primitive.duration

            total_motion_duration += primitive.duration

            current_twist = primitive_twist

            current_steering = target_angles

        # ====================================================
        # FINAL TIME VALIDATION
        # ====================================================

        for index in range(1, len(points)):

            if (
                points[index].t
                <= points[index - 1].t
            ):

                raise RuntimeError(
                    "Trajectory timestamps must be strictly increasing."
                )

        # ====================================================
        # BUILD RESULT
        # ====================================================

        return Trajectory(
            points=tuple(points),
            motion_duration=total_motion_duration,
            steering_transition_duration=(
                total_steering_duration
            ),
            velocity_discontinuities=tuple(diagnostics)
        )
