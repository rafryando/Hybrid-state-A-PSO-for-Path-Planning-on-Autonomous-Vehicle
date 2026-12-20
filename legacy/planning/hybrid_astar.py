
import heapq
import itertools
import math

from .state import VehicleState
from .node import HybridAStarNode
from .motion_primitives import MotionPrimitiveGenerator
from .state_discretization import StateDiscretizer
from .heuristic import HybridAStarHeuristic


class HybridAStar:
    """
    Hybrid A* search engine with:

    - Vehicle footprint collision checking.
    - Exact constant-body-twist motion primitive sampling.
    - Optional wheel kinematic validation.
    - Optional steering transition validation.
    - Steering-aware state discretization.

    Supported motion primitives:

    - Forward
    - Reverse
    - Crab-left
    - Crab-right
    - Diagonal left/right (in-phase 4WS, optional)
    - Zero-turn CCW (simulation candidate)
    - Zero-turn CW (simulation candidate)

    Steering validation is enabled only when explicitly requested.

    When enabled, the initial VehicleState must contain measured
    or explicitly configured FL, FR, RL, RR steering angles.

    Transition cost is an equivalent geometric search cost (m),
    not actual vehicle travel time.

    Collision checking uses discrete sampling of the exact
    constant-body-twist primitive trajectory. It is an approximation
    of continuous swept-footprint collision checking.
    """

    WHEEL_NAMES = ("FL", "FR", "RL", "RR")

    # =========================================================
    # INITIALIZATION
    # =========================================================

    def __init__(
        self,
        motion_generator=None,
        discretizer=None,
        goal_position_tolerance=0.25,
        goal_orientation_tolerance=math.radians(15),
        max_iterations=10000,
        collision_checker=None,
        collision_check_step=None,
        rotation_cost_radius=0.5,
        sequence_validator=None,
        steering_transition_time=1.0,
        enable_steering_validation=False,
        motion_cost_factors=None
    ):
        """
        motion_cost_factors:
            Optional {direction: factor} multiplying the translational
            cost of primitives with that direction (e.g. crab_left,
            diagonal_right). Factors must be >= 1 so the distance-based
            heuristic stays a lower bound. Missing directions use 1.0.
            Default None keeps every primitive at its geometric cost.
        """

        # -----------------------------------------------------
        # COMPONENTS
        # -----------------------------------------------------

        self.motion_generator = (
            motion_generator
            if motion_generator is not None
            else MotionPrimitiveGenerator()
        )

        self.discretizer = (
            discretizer
            if discretizer is not None
            else StateDiscretizer()
        )

        self.collision_checker = collision_checker

        # -----------------------------------------------------
        # PARAMETER VALIDATION
        # -----------------------------------------------------

        if (
            isinstance(goal_position_tolerance, bool)
            or not isinstance(
                goal_position_tolerance,
                (int, float)
            )
            or not math.isfinite(goal_position_tolerance)
            or goal_position_tolerance < 0
        ):
            raise ValueError(
                "Position tolerance must be non-negative and finite."
            )

        if (
            isinstance(goal_orientation_tolerance, bool)
            or not isinstance(
                goal_orientation_tolerance,
                (int, float)
            )
            or not math.isfinite(goal_orientation_tolerance)
            or goal_orientation_tolerance < 0
        ):
            raise ValueError(
                "Orientation tolerance must be non-negative and finite."
            )

        if (
            not isinstance(max_iterations, int)
            or isinstance(max_iterations, bool)
            or max_iterations <= 0
        ):
            raise ValueError(
                "Maximum iterations must be a positive integer."
            )

        if (
            isinstance(rotation_cost_radius, bool)
            or not isinstance(
                rotation_cost_radius,
                (int, float)
            )
            or not math.isfinite(rotation_cost_radius)
            or rotation_cost_radius <= 0
        ):
            raise ValueError(
                "Rotation cost radius must be positive and finite."
            )

        if not isinstance(enable_steering_validation, bool):
            raise ValueError(
                "enable_steering_validation must be boolean."
            )

        self.goal_position_tolerance = float(
            goal_position_tolerance
        )

        self.goal_orientation_tolerance = float(
            goal_orientation_tolerance
        )

        self.max_iterations = max_iterations

        self.rotation_cost_radius = float(
            rotation_cost_radius
        )

        # -----------------------------------------------------
        # STEERING VALIDATION CONFIGURATION
        # -----------------------------------------------------

        self.enable_steering_validation = (
            enable_steering_validation
        )

        self.sequence_validator = sequence_validator

        if self.enable_steering_validation:

            if self.sequence_validator is None:
                raise ValueError(
                    "A sequence_validator is required when "
                    "steering validation is enabled."
                )

            if not callable(
                getattr(
                    self.sequence_validator,
                    "validate_sequence",
                    None
                )
            ):
                raise TypeError(
                    "sequence_validator must provide "
                    "validate_sequence()."
                )

            if (
                isinstance(steering_transition_time, bool)
                or not isinstance(
                    steering_transition_time,
                    (int, float)
                )
                or not math.isfinite(steering_transition_time)
                or steering_transition_time <= 0
            ):
                raise ValueError(
                    "Steering transition time must be positive "
                    "and finite."
                )

            self.steering_transition_time = float(
                steering_transition_time
            )

        else:

            self.steering_transition_time = None

        # -----------------------------------------------------
        # COLLISION SAMPLING CONFIGURATION
        # -----------------------------------------------------

        if collision_check_step is None:

            if collision_checker is not None:

                collision_check_step = (
                    collision_checker.environment.resolution / 2.0
                )

            else:

                collision_check_step = 0.1

        if (
            isinstance(collision_check_step, bool)
            or not isinstance(
                collision_check_step,
                (int, float)
            )
            or not math.isfinite(collision_check_step)
            or collision_check_step <= 0
        ):
            raise ValueError(
                "Collision check step must be positive and finite."
            )

        self.collision_check_step = float(
            collision_check_step
        )

        # -----------------------------------------------------
        # MOTION COST FACTORS
        # -----------------------------------------------------

        factors = {}

        for direction, factor in (motion_cost_factors or {}).items():

            if (
                not isinstance(direction, str)
                or isinstance(factor, bool)
                or not isinstance(factor, (int, float))
                or not math.isfinite(factor)
                or factor < 1.0
            ):
                raise ValueError(
                    "motion_cost_factors must map direction names to "
                    "finite factors >= 1.0."
                )

            factors[direction] = float(factor)

        self.motion_cost_factors = factors

        # -----------------------------------------------------
        # SEARCH STATISTICS
        # -----------------------------------------------------

        self.reset_statistics()

    # =========================================================
    # SEARCH STATISTICS
    # =========================================================

    def reset_statistics(self):

        self.iterations = 0
        self.path_cost = math.inf

        self.collision_rejections = 0
        self.expanded_nodes = 0

        self.kinematic_rejections = 0
        self.steering_transition_rejections = 0

    def get_statistics(self):

        return {
            "iterations": self.iterations,
            "expanded_nodes": self.expanded_nodes,
            "path_cost": self.path_cost,
            "collision_rejections": self.collision_rejections,
            "kinematic_rejections": self.kinematic_rejections,
            "steering_transition_rejections": (
                self.steering_transition_rejections
            )
        }

    # =========================================================
    # HEURISTIC
    # =========================================================

    def heuristic(self, state, goal):

        return HybridAStarHeuristic.euclidean_distance(
            state,
            goal
        )

    # =========================================================
    # TRANSITION COST
    # =========================================================

    def calculate_transition_cost(self, primitive):
        """
        Calculate equivalent geometric movement cost.

        C_trans = speed * duration * factor(direction)

        C_rot = R_eq * |angular_velocity| * duration

        factor(direction) comes from motion_cost_factors (default 1.0).

        C_total = C_trans + C_rot

        Unit: meter (m).

        This is a geometric search cost, not actual
        vehicle travel time.
        """

        speed = primitive.speed
        duration = primitive.duration

        angular_velocity = getattr(
            primitive,
            "angular_velocity",
            0.0
        )

        if (
            isinstance(speed, bool)
            or not isinstance(speed, (int, float))
            or not math.isfinite(speed)
            or speed < 0
        ):
            raise ValueError(
                "Primitive speed must be non-negative and finite."
            )

        if (
            isinstance(duration, bool)
            or not isinstance(duration, (int, float))
            or not math.isfinite(duration)
            or duration <= 0
        ):
            raise ValueError(
                "Primitive duration must be positive and finite."
            )

        if (
            isinstance(angular_velocity, bool)
            or not isinstance(angular_velocity, (int, float))
            or not math.isfinite(angular_velocity)
        ):
            raise ValueError(
                "Primitive angular velocity must be finite."
            )

        translational_cost = (
            speed
            * duration
            * self.motion_cost_factors.get(
                getattr(primitive, "direction", None),
                1.0
            )
        )

        rotational_cost = (
            self.rotation_cost_radius
            * abs(angular_velocity)
            * duration
        )

        transition_cost = (
            translational_cost + rotational_cost
        )

        if (
            not math.isfinite(transition_cost)
            or transition_cost <= 0
        ):
            raise ValueError(
                f"Invalid transition cost for primitive "
                f"'{primitive.name}': {transition_cost}"
            )

        return transition_cost

    # =========================================================
    # GOAL VALIDATION
    # =========================================================

    def is_goal_reached(self, state, goal):

        position_error = state.distance_to(goal)

        orientation_error = (
            state.orientation_difference(goal)
        )

        return (
            position_error <= self.goal_position_tolerance
            and
            orientation_error <= self.goal_orientation_tolerance
        )

    # =========================================================
    # PATH RECONSTRUCTION
    # =========================================================

    def reconstruct_path(self, node):

        path = []

        current = node

        while current is not None:

            path.append(current)

            current = current.parent

        path.reverse()

        return path

    # =========================================================
    # STEERING CONFIGURATION
    # =========================================================

    def validate_initial_steering_configuration(self, start):
        """
        Require explicit initial steering configuration when
        steering validation is enabled.
        """

        if not isinstance(start, VehicleState):
            raise TypeError(
                "start must be a VehicleState."
            )

        if not start.has_steering_configuration:
            raise ValueError(
                "Steering validation requires an explicit initial "
                "steering configuration in VehicleState. "
                "Provide FL, FR, RL, RR angles."
            )

        angles = start.steering_dict

        if (
            not isinstance(angles, dict)
            or set(angles.keys()) != set(self.WHEEL_NAMES)
        ):
            raise ValueError(
                "Initial steering configuration must contain "
                "FL, FR, RL, and RR."
            )

        return angles

    def validate_successor_steering(
        self,
        current_state,
        successor_state,
        primitive
    ):
        """
        Validate one candidate primitive and its steering transition.

        Returns:
            (validated_state, validation_result)

        If infeasible:
            (None, validation_result)

        The resulting steering angles are attached to
        the successor VehicleState.
        """

        if not self.enable_steering_validation:

            return successor_state, None

        if not current_state.has_steering_configuration:
            raise ValueError(
                "Current state has no steering configuration."
            )

        initial_angles = current_state.steering_dict

        result = self.sequence_validator.validate_sequence(
            primitives=[primitive],
            initial_steering_angles=initial_angles,
            transition_time=self.steering_transition_time,
            vehicle_stopped=True
        )

        if not result.get("feasible", False):

            return None, result

        final_angles = result.get(
            "final_steering_angles"
        )

        if (
            not isinstance(final_angles, dict)
            or set(final_angles.keys()) != set(self.WHEEL_NAMES)
        ):
            raise ValueError(
                "Sequence validator returned an invalid "
                "final steering configuration."
            )

        steering_tuple = tuple(
            float(final_angles[wheel])
            for wheel in self.WHEEL_NAMES
        )

        validated_state = (
            successor_state.with_steering_angles(
                steering_tuple
            )
        )

        return validated_state, result

    # =========================================================
    # EXACT MOTION PRIMITIVE COLLISION CHECKING
    # =========================================================

    def is_motion_collision(
        self,
        start_state,
        end_state,
        primitive=None
    ):
        """
        Check collision along a motion segment.

        When primitive is provided:

            Sample the constant-body-twist trajectory using
            MotionPrimitiveGenerator.sample_trajectory().

        When primitive is None:

            Use legacy linear position and angular interpolation
            for backward compatibility.

        Sampling density is determined from an upper bound
        on the linear velocity of the outermost vehicle
        footprint points.

        Note:
            This remains discrete swept-footprint approximation,
            not continuous collision detection.
        """

        if self.collision_checker is None:

            return False

        # -----------------------------------------------------
        # FOOTPRINT RADIUS
        # -----------------------------------------------------

        footprint_radius = math.hypot(
            self.collision_checker.half_length,
            self.collision_checker.half_width
        )

        # =====================================================
        # EXACT MOTION PRIMITIVE SAMPLING
        # =====================================================

        if primitive is not None:

            # -------------------------------------------------
            # CHECK REQUIRED GENERATOR METHODS
            # -------------------------------------------------

            sample_method = getattr(
                self.motion_generator,
                "sample_trajectory",
                None
            )

            velocity_method = getattr(
                self.motion_generator,
                "get_body_velocity",
                None
            )

            if not callable(sample_method):
                raise TypeError(
                    "Motion generator must provide "
                    "sample_trajectory()."
                )

            if not callable(velocity_method):
                raise TypeError(
                    "Motion generator must provide "
                    "get_body_velocity()."
                )

            # -------------------------------------------------
            # BODY TWIST
            # -------------------------------------------------

            u, v, r = velocity_method(primitive)

            duration = primitive.duration

            translational_speed = math.hypot(
                u,
                v
            )

            # -------------------------------------------------
            # UPPER BOUND OF FOOTPRINT POINT SPEED
            # -------------------------------------------------
            #
            # Any point located at radius <= R from the
            # vehicle center has a speed bounded by:
            #
            # V_point <= sqrt(u^2 + v^2) + |r| * R
            #
            # This also accounts for simultaneous translation
            # and rotation if such a primitive is added later.
            # -------------------------------------------------

            maximum_point_speed = (
                translational_speed
                + abs(r) * footprint_radius
            )

            if (
                not math.isfinite(maximum_point_speed)
                or maximum_point_speed < 0
            ):
                raise ValueError(
                    "Invalid maximum footprint-point speed."
                )

            maximum_point_displacement = (
                maximum_point_speed * duration
            )

            # -------------------------------------------------
            # NUMBER OF SAMPLING INTERVALS
            # -------------------------------------------------

            number_of_steps = max(
                1,
                math.ceil(
                    maximum_point_displacement
                    / self.collision_check_step
                )
            )

            # -------------------------------------------------
            # GENERATE ACTUAL PRIMITIVE TRAJECTORY
            # -------------------------------------------------

            samples = sample_method(
                state=start_state,
                primitive=primitive,
                number_of_steps=number_of_steps
            )

            if not samples:

                raise ValueError(
                    "Motion primitive sampling returned no states."
                )

            # -------------------------------------------------
            # ENDPOINT CONSISTENCY CHECK
            # -------------------------------------------------

            generated_endpoint = samples[-1]

            endpoint_tolerance = max(
                1e-7,
                self.collision_check_step * 1e-6
            )

            position_error = (
                generated_endpoint.distance_to(end_state)
            )

            orientation_error = (
                generated_endpoint.orientation_difference(
                    end_state
                )
            )

            if (
                position_error > endpoint_tolerance
                or orientation_error > 1e-7
            ):

                raise ValueError(
                    "Motion primitive endpoint does not match "
                    "the supplied successor state. "
                    f"Position error: {position_error:.9g} m, "
                    f"orientation error: {orientation_error:.9g} rad."
                )

            # -------------------------------------------------
            # CHECK ALL SAMPLED FOOTPRINT POSES
            # -------------------------------------------------

            for sample_state in samples:

                if self.collision_checker.is_pose_collision(
                    sample_state.x,
                    sample_state.y,
                    sample_state.theta
                ):

                    return True

            return False

        # =====================================================
        # LEGACY ENDPOINT INTERPOLATION
        # =====================================================

        dx = end_state.x - start_state.x

        dy = end_state.y - start_state.y

        distance = math.hypot(
            dx,
            dy
        )

        dtheta = (
            end_state.theta
            - start_state.theta
            + math.pi
        ) % (2.0 * math.pi) - math.pi

        rotational_distance = (
            abs(dtheta) * footprint_radius
        )

        total_motion = max(
            distance,
            rotational_distance
        )

        number_of_steps = max(
            1,
            math.ceil(
                total_motion / self.collision_check_step
            )
        )

        for i in range(number_of_steps + 1):

            ratio = i / number_of_steps

            x = (
                start_state.x
                + ratio * dx
            )

            y = (
                start_state.y
                + ratio * dy
            )

            theta = (
                start_state.theta
                + ratio * dtheta
            )

            if self.collision_checker.is_pose_collision(
                x,
                y,
                theta
            ):

                return True

        return False

    # =========================================================
    # PATH VALIDATION
    # =========================================================

    def validate_path(self, path):
        """
        Revalidate the complete path.

        Every segment is checked using the motion primitive
        stored in the destination node.

        The initial pose is also checked independently.
        """

        if not path:

            return False

        if self.collision_checker is None:

            return True

        # -----------------------------------------------------
        # INITIAL POSE
        # -----------------------------------------------------

        if self.collision_checker.is_pose_collision(
            path[0].state.x,
            path[0].state.y,
            path[0].state.theta
        ):

            return False

        # -----------------------------------------------------
        # EVERY MOTION SEGMENT
        # -----------------------------------------------------

        for i in range(len(path) - 1):

            current_node = path[i]

            next_node = path[i + 1]

            if next_node.primitive is None:

                return False

            if self.is_motion_collision(
                start_state=current_node.state,
                end_state=next_node.state,
                primitive=next_node.primitive
            ):

                return False

        return True

    # =========================================================
    # HYBRID A* SEARCH
    # =========================================================

    def search(self, start, goal):
        """
        Execute Hybrid A* search.

        Args:
            start:
                Initial VehicleState.

            goal:
                Target VehicleState.

        Returns:
            List of HybridAStarNode objects if successful.
            None if no path is found.

        When steering validation is enabled, start must contain
        explicit FL, FR, RL, RR steering angles.
        """

        self.reset_statistics()

        if not isinstance(start, VehicleState):

            raise TypeError(
                "start must be a VehicleState."
            )

        if not isinstance(goal, VehicleState):

            raise TypeError(
                "goal must be a VehicleState."
            )

        # -----------------------------------------------------
        # INITIAL STEERING CONFIGURATION
        # -----------------------------------------------------

        if self.enable_steering_validation:

            self.validate_initial_steering_configuration(
                start
            )

        # -----------------------------------------------------
        # INITIAL COLLISION CHECK
        # -----------------------------------------------------

        if self.collision_checker is not None:

            if self.collision_checker.is_pose_collision(
                start.x,
                start.y,
                start.theta
            ):

                return None

        # -----------------------------------------------------
        # INITIAL NODE
        # -----------------------------------------------------

        start_node = HybridAStarNode(
            state=start,
            g_cost=0.0,
            h_cost=self.heuristic(
                start,
                goal
            )
        )

        counter = itertools.count()

        open_set = []

        heapq.heappush(
            open_set,
            (
                start_node.f_cost,
                start_node.h_cost,
                next(counter),
                start_node
            )
        )

        start_key = self.discretizer.discretize(
            start
        )

        best_g = {
            start_key: 0.0
        }

        closed_set = {}

        iterations = 0

        # =====================================================
        # MAIN SEARCH LOOP
        # =====================================================

        while (
            open_set
            and iterations < self.max_iterations
        ):

            _, _, _, current_node = heapq.heappop(
                open_set
            )

            current_state = current_node.state

            current_key = self.discretizer.discretize(
                current_state
            )

            # -------------------------------------------------
            # IGNORE OUTDATED QUEUE ENTRIES
            # -------------------------------------------------

            if current_node.g_cost > (
                best_g.get(
                    current_key,
                    math.inf
                ) + 1e-9
            ):

                continue

            # -------------------------------------------------
            # IGNORE ALREADY PROCESSED STATES
            # -------------------------------------------------

            if current_node.g_cost >= (
                closed_set.get(
                    current_key,
                    math.inf
                ) - 1e-9
            ):

                continue

            closed_set[current_key] = (
                current_node.g_cost
            )

            iterations += 1

            self.expanded_nodes += 1

            # -------------------------------------------------
            # GOAL CHECK
            # -------------------------------------------------

            if self.is_goal_reached(
                current_state,
                goal
            ):

                path = self.reconstruct_path(
                    current_node
                )

                if not self.validate_path(path):

                    self.iterations = iterations

                    return None

                self.iterations = iterations

                self.path_cost = current_node.g_cost

                return path

            # -------------------------------------------------
            # GENERATE SUCCESSORS
            # -------------------------------------------------

            successors = (
                self.motion_generator.generate_all_successors(
                    current_state
                )
            )

            for successor_state, primitive in successors:

                # =============================================
                # KINEMATIC AND STEERING VALIDATION
                # =============================================

                if self.enable_steering_validation:

                    (
                        validated_state,
                        validation_result
                    ) = self.validate_successor_steering(
                        current_state=current_state,
                        successor_state=successor_state,
                        primitive=primitive
                    )

                    if validated_state is None:

                        self.kinematic_rejections += 1

                        if validation_result is not None:

                            primitive_results = (
                                validation_result.get(
                                    "primitive_results",
                                    []
                                )
                            )

                            transition_results = (
                                validation_result.get(
                                    "transition_results",
                                    []
                                )
                            )

                            if (
                                primitive_results
                                and primitive_results[-1].get(
                                    "feasible",
                                    False
                                )
                                and transition_results
                                and not transition_results[-1].get(
                                    "feasible",
                                    False
                                )
                            ):

                                self.steering_transition_rejections += 1

                        continue

                    successor_state = validated_state

                # =============================================
                # EXACT MOTION PRIMITIVE COLLISION CHECKING
                # =============================================

                if self.is_motion_collision(
                    start_state=current_state,
                    end_state=successor_state,
                    primitive=primitive
                ):

                    self.collision_rejections += 1

                    continue

                # =============================================
                # STATE DISCRETIZATION
                # =============================================

                successor_key = (
                    self.discretizer.discretize(
                        successor_state
                    )
                )

                # =============================================
                # TRANSITION COST
                # =============================================

                transition_cost = (
                    self.calculate_transition_cost(
                        primitive
                    )
                )

                tentative_g = (
                    current_node.g_cost
                    + transition_cost
                )

                # ---------------------------------------------
                # IGNORE EQUAL OR WORSE ROUTES
                # ---------------------------------------------

                if tentative_g >= (
                    best_g.get(
                        successor_key,
                        math.inf
                    ) - 1e-9
                ):

                    continue

                best_g[successor_key] = tentative_g

                # =============================================
                # CREATE SUCCESSOR NODE
                # =============================================

                successor_node = HybridAStarNode(
                    state=successor_state,
                    g_cost=tentative_g,
                    h_cost=self.heuristic(
                        successor_state,
                        goal
                    ),
                    parent=current_node,
                    primitive=primitive
                )

                heapq.heappush(
                    open_set,
                    (
                        successor_node.f_cost,
                        successor_node.h_cost,
                        next(counter),
                        successor_node
                    )
                )

        # =====================================================
        # SEARCH FAILED
        # =====================================================

        self.iterations = iterations

        self.path_cost = math.inf

        return None
