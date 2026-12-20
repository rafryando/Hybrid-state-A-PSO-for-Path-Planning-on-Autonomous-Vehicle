
import math

from .motion_primitive_transition_validator import (
    MotionPrimitiveTransitionValidator
)


class MotionPrimitiveSequenceValidator:
    """
    Validate an ordered sequence of motion primitives.

    Steering transitions are checked before each primitive.
    The vehicle is assumed to be stationary during steering
    reconfiguration.

    The final steering configuration of one primitive becomes
    the initial steering configuration of the next primitive.
    """

    WHEEL_NAMES = ("FL", "FR", "RL", "RR")

    def __init__(
        self,
        primitive_validator,
        transition_validator
    ):
        if primitive_validator is None:
            raise ValueError(
                "primitive_validator cannot be None."
            )

        if not isinstance(
            transition_validator,
            MotionPrimitiveTransitionValidator
        ):
            raise TypeError(
                "transition_validator must be a "
                "MotionPrimitiveTransitionValidator."
            )

        if not callable(
            getattr(primitive_validator, "validate", None)
        ):
            raise TypeError(
                "primitive_validator must provide validate()."
            )

        self.primitive_validator = primitive_validator
        self.transition_validator = transition_validator

    @staticmethod
    def validate_time(transition_time):
        if (
            isinstance(transition_time, bool)
            or not isinstance(transition_time, (int, float))
        ):
            raise ValueError(
                "transition_time must be numeric."
            )

        if not math.isfinite(transition_time):
            raise ValueError(
                "transition_time must be finite."
            )

        if transition_time <= 0:
            raise ValueError(
                "transition_time must be positive."
            )

    @classmethod
    def validate_steering_configuration(cls, angles):
        if not isinstance(angles, dict):
            raise ValueError(
                "Steering configuration must be a dictionary."
            )

        if set(angles.keys()) != set(cls.WHEEL_NAMES):
            raise ValueError(
                "Steering configuration must contain "
                "FL, FR, RL, and RR."
            )

        validated = {}

        for wheel in cls.WHEEL_NAMES:
            angle = angles[wheel]

            if (
                isinstance(angle, bool)
                or not isinstance(angle, (int, float))
            ):
                raise ValueError(
                    f"Invalid steering angle for {wheel}."
                )

            if not math.isfinite(angle):
                raise ValueError(
                    f"Steering angle for {wheel} must be finite."
                )

            validated[wheel] = float(angle)

        return validated

    @classmethod
    def extract_steering_angles(
        cls,
        wheel_states,
        previous_angles
    ):
        """
        Extract steering angles from VehicleModel wheel states.

        If a wheel has zero linear velocity, its steering angle
        may be undefined. In that case, retain its previous
        mechanical steering angle.
        """

        if not isinstance(wheel_states, dict):
            raise ValueError(
                "VehicleModel wheel_states must be a dictionary."
            )

        previous_angles = cls.validate_steering_configuration(
            previous_angles
        )

        angles = {}

        for wheel in cls.WHEEL_NAMES:
            if wheel not in wheel_states:
                raise ValueError(
                    f"Missing wheel state: {wheel}."
                )

            wheel_state = wheel_states[wheel]

            if not isinstance(wheel_state, dict):
                raise ValueError(
                    f"Invalid wheel state structure for {wheel}."
                )

            angle = wheel_state.get("steering_angle")

            if angle is None:
                angle = previous_angles[wheel]

            if (
                isinstance(angle, bool)
                or not isinstance(angle, (int, float))
            ):
                raise ValueError(
                    f"Invalid steering angle for {wheel}."
                )

            if not math.isfinite(angle):
                raise ValueError(
                    f"Non-finite steering angle for {wheel}."
                )

            angles[wheel] = float(angle)

        return angles

    @staticmethod
    def _failure_result(
        primitives,
        index,
        primitive_results,
        transition_results,
        initial_angles,
        current_angles,
        violations
    ):
        return {
            "feasible": False,
            "primitive_count": len(primitives),
            "validated_primitive_count": len(
                primitive_results
            ),
            "validated_transition_count": len(
                transition_results
            ),
            "failed_index": index,
            "primitive_results": primitive_results,
            "transition_results": transition_results,
            "initial_steering_angles": dict(initial_angles),
            "final_steering_angles": dict(current_angles),
            "violations": violations
        }

    def validate_sequence(
        self,
        primitives,
        initial_steering_angles,
        transition_time,
        vehicle_stopped=True
    ):
        """
        Validate an ordered motion primitive sequence.

        Args:
            primitives:
                Ordered list or tuple of MotionPrimitive objects.

            initial_steering_angles:
                Initial FL, FR, RL, RR steering angles in radians.

            transition_time:
                Available stationary steering transition time (s).

            vehicle_stopped:
                Whether the vehicle is stationary during
                steering transitions.

        Returns:
            Dictionary containing feasibility, validation
            results, final steering configuration and diagnostics.
        """

        if not isinstance(primitives, (list, tuple)):
            raise ValueError(
                "primitives must be a list or tuple."
            )

        if len(primitives) == 0:
            raise ValueError(
                "Motion primitive sequence cannot be empty."
            )

        self.validate_time(transition_time)

        if not isinstance(vehicle_stopped, bool):
            raise ValueError(
                "vehicle_stopped must be a boolean."
            )

        initial_angles = self.validate_steering_configuration(
            initial_steering_angles
        )

        current_angles = dict(initial_angles)

        primitive_results = []
        transition_results = []
        violations = []

        for index, primitive in enumerate(primitives):

            # 1. Predict the wheel configuration required by
            #    the candidate primitive.
            #
            # dt=None prevents this validation from performing
            # a second steering-rate check. Steering transition
            # timing is handled by transition_validator.

            primitive_result = self.primitive_validator.validate(
                primitive=primitive,
                previous_steering_angles=current_angles,
                dt=None
            )

            primitive_results.append(primitive_result)

            if not primitive_result.get("feasible", False):
                violations.append(
                    f"Primitive {index} "
                    f"({primitive.name}) is infeasible."
                )

                violations.extend(
                    primitive_result.get("violations", [])
                )

                return self._failure_result(
                    primitives,
                    index,
                    primitive_results,
                    transition_results,
                    initial_angles,
                    current_angles,
                    violations
                )

            # 2. Extract the steering configuration required
            #    by the candidate primitive.
            next_angles = self.extract_steering_angles(
                primitive_result["wheel_states"],
                current_angles
            )

            # 3. Validate the steering transition BEFORE
            #    executing the candidate primitive.

            transition_result = self.transition_validator.validate(
                previous_angles=current_angles,
                next_angles=next_angles,
                transition_time=transition_time,
                vehicle_stopped=vehicle_stopped
            )

            transition_results.append(transition_result)

            if not transition_result.get("feasible", False):
                violations.append(
                    f"Steering transition before primitive "
                    f"{index} ({primitive.name}) is infeasible."
                )

                violations.extend(
                    transition_result.get("violations", [])
                )

                return self._failure_result(
                    primitives,
                    index,
                    primitive_results,
                    transition_results,
                    initial_angles,
                    current_angles,
                    violations
                )

            # 4. Carry the resulting steering configuration
            #    into the next primitive.
            current_angles = next_angles

        return {
            "feasible": True,
            "primitive_count": len(primitives),
            "validated_primitive_count": len(primitives),
            "validated_transition_count": len(primitives),
            "failed_index": None,
            "primitive_results": primitive_results,
            "transition_results": transition_results,
            "initial_steering_angles": dict(initial_angles),
            "final_steering_angles": dict(current_angles),
            "violations": []
        }
