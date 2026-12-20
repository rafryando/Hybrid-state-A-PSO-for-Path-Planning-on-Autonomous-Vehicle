
import math

from vehicle.vehicle_model import VehicleModel


def check(name, condition):
    if condition:
        print(f"[PASS] {name}")
        return True

    print(f"[FAIL] {name}")
    return False


def create_vehicle(
    max_steering_rate=100.0,
    max_wheel_speed=1.0
):
    return VehicleModel(
        wheelbase=0.6,
        track_width=0.4,
        wheel_radius=0.1,
        max_steering_angle=math.radians(90),
        max_steering_rate=max_steering_rate,
        max_wheel_angular_speed=max_wheel_speed
    )


def main():

    print("=" * 65)
    print("VEHICLE MODEL ZERO-TURN INTEGRATION TEST")
    print("=" * 65)

    vehicle = create_vehicle()
    results = []

    # Test 1: CCW zero-turn.
    ccw = vehicle.evaluate_zero_turn(
        yaw_rate=0.2,
        max_yaw_rate=0.3
    )

    results.append(check(
        "CCW zero-turn accepted",
        ccw["feasible"]
    ))

    # Test 2: Four wheel states.
    results.append(check(
        "Four wheel states generated",
        len(ccw["wheel_states"]) == 4
    ))

    # Test 3: Posisi dan arah steering berada dalam batas.
    results.append(check(
        "Steering angles within vehicle limits",
        all(
            abs(state["steering_angle"]) <= math.radians(90) + 1e-9
            for state in ccw["wheel_states"].values()
        )
    ))

    # Test 4: Kecepatan motor berada dalam batas.
    results.append(check(
        "Wheel speeds within vehicle limits",
        all(
            abs(state["angular_speed"]) <= 1.0 + 1e-9
            for state in ccw["wheel_states"].values()
        )
    ))

    # Test 5: CW zero-turn.
    cw = vehicle.evaluate_zero_turn(
        yaw_rate=-0.2,
        max_yaw_rate=0.3
    )

    results.append(check(
        "CW zero-turn accepted",
        cw["feasible"]
    ))

    # Test 6: Yaw rate violation.
    excessive_yaw = vehicle.evaluate_zero_turn(
        yaw_rate=0.4,
        max_yaw_rate=0.3
    )

    results.append(check(
        "Yaw rate violation detected",
        not excessive_yaw["feasible"]
    ))

    # Test 7: Wheel speed violation.
    slow_motor_limit = create_vehicle(
        max_wheel_speed=0.5
    )

    excessive_speed = slow_motor_limit.evaluate_zero_turn(
        yaw_rate=0.2,
        max_yaw_rate=0.3
    )

    results.append(check(
        "Wheel speed violation detected",
        not excessive_speed["feasible"]
    ))

    # Test 8: Steering rate violation.
    slow_steering = create_vehicle(
        max_steering_rate=0.1
    )

    previous_angles = {
        "FL": 0.0,
        "FR": 0.0,
        "RL": 0.0,
        "RR": 0.0
    }

    excessive_rate = slow_steering.evaluate_zero_turn(
        yaw_rate=0.2,
        max_yaw_rate=0.3,
        previous_angles=previous_angles,
        dt=0.1
    )

    results.append(check(
        "Steering rate violation detected",
        not excessive_rate["feasible"]
        and not excessive_rate["checks"]["steering_rate"]["feasible"]
    ))

    # Test 9: Previous steering angles with sufficient rate.
    current_angles = {
        name: state["steering_angle"]
        for name, state in ccw["wheel_states"].items()
    }

    transition = vehicle.evaluate_zero_turn(
        yaw_rate=0.2,
        max_yaw_rate=0.3,
        previous_angles=current_angles,
        dt=0.1
    )

    results.append(check(
        "Previous steering state accepted",
        transition["feasible"]
    ))

    # Test 10: Missing dt must be rejected.
    try:
        vehicle.evaluate_zero_turn(
            yaw_rate=0.2,
            max_yaw_rate=0.3,
            previous_angles=previous_angles
        )
        missing_dt_rejected = False

    except ValueError:
        missing_dt_rejected = True

    results.append(check(
        "Missing dt rejected",
        missing_dt_rejected
    ))

    # Test 11: Invalid dt must be rejected.
    try:
        vehicle.evaluate_zero_turn(
            yaw_rate=0.2,
            max_yaw_rate=0.3,
            previous_angles=previous_angles,
            dt=0.0
        )
        invalid_dt_rejected = False

    except ValueError:
        invalid_dt_rejected = True

    results.append(check(
        "Invalid dt rejected",
        invalid_dt_rejected
    ))

    # Test 12: Existing translational evaluation remains available.
    translation = vehicle.evaluate_motion(
        u=0.2,
        v=0.0,
        r=0.0
    )

    results.append(check(
        "Existing evaluate_motion remains available",
        "feasible" in translation
        and "wheel_states" in translation
        and "checks" in translation
    ))

    print("-" * 65)
    print(f"Passed: {sum(results)}/{len(results)}")

    print("\nCCW ZERO-TURN REPORT")
    print("-" * 65)

    for name, state in ccw["wheel_states"].items():
        print(
            f"{name}: "
            f"steering={math.degrees(state['steering_angle']):.2f} deg, "
            f"wheel_speed={state['angular_speed']:.4f} rad/s, "
            f"reversed={state['representation_reversed']}"
        )

    if all(results):
        print("\nALL VEHICLE ZERO-TURN TESTS PASSED!")
    else:
        print("\nSOME TESTS FAILED!")


if __name__ == "__main__":
    main()
