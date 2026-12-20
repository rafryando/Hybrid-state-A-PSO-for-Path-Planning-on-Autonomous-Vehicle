
import math

from vehicle.zero_turn_kinematics import ZeroTurnKinematics
from vehicle.zero_turn_validator import ZeroTurnValidator


def check(name, condition):
    if condition:
        print(f"[PASS] {name}")
        return True

    print(f"[FAIL] {name}")
    return False


def create_validator(
    max_steering_deg=90,
    max_motor_speed=1.0,
    max_yaw_rate=0.3
):
    model = ZeroTurnKinematics(
        wheelbase=0.6,
        track_width=0.4,
        wheel_radius=0.1
    )

    return ZeroTurnValidator(
        kinematics=model,
        max_steering_angle=math.radians(max_steering_deg),
        max_wheel_angular_speed=max_motor_speed,
        max_yaw_rate=max_yaw_rate
    )


def main():

    print("=" * 65)
    print("ZERO-TURN VALIDATOR TEST")
    print("=" * 65)

    results = []

    # Test 1: Zero-turn feasible pada batas ilustratif.
    validator = create_validator()

    result = validator.validate(0.2)

    results.append(check(
        "Valid zero-turn command accepted",
        result.feasible
    ))

    # Test 2: Seluruh roda memiliki perintah.
    results.append(check(
        "Four wheel commands available",
        len(result.wheel_commands) == 4
    ))

    # Test 3: Steering berada dalam batas 90 derajat.
    results.append(check(
        "Steering angles within limits",
        all(
            abs(c.steering_angle) <= math.radians(90) + 1e-9
            for c in result.wheel_commands.values()
        )
    ))

    # Test 4: Dua roda menggunakan representasi terbalik.
    results.append(check(
        "Equivalent steering representation selected",
        sum(
            c.representation_reversed
            for c in result.wheel_commands.values()
        ) == 2
    ))

    # Test 5: Kecepatan motor berada dalam batas.
    results.append(check(
        "Motor speeds within limits",
        all(
            abs(c.angular_speed) <= 1.0 + 1e-9
            for c in result.wheel_commands.values()
        )
    ))

    # Test 6: Representasi steering tetap konsisten.
    results.append(check(
        "Wheel velocity consistency preserved",
        all(
            math.isclose(
                c.linear_speed * math.cos(c.steering_angle),
                validator.kinematics.calculate(0.2)[name].vx,
                abs_tol=1e-8
            )
            and math.isclose(
                c.linear_speed * math.sin(c.steering_angle),
                validator.kinematics.calculate(0.2)[name].vy,
                abs_tol=1e-8
            )
            for name, c in result.wheel_commands.items()
        )
    ))

    # Test 7: Batas steering terlalu kecil harus ditolak.
    restrictive_steering = create_validator(
        max_steering_deg=45
    )

    result_steering = restrictive_steering.validate(0.2)

    results.append(check(
        "Steering limit violation detected",
        not result_steering.feasible
        and any(
            "STEERING_LIMIT_EXCEEDED" in v
            for v in result_steering.violations
        )
    ))

    # Test 8: Batas kecepatan motor terlalu kecil.
    restrictive_motor = create_validator(
        max_motor_speed=0.5
    )

    result_motor = restrictive_motor.validate(0.2)

    results.append(check(
        "Motor speed violation detected",
        not result_motor.feasible
        and any(
            "WHEEL_SPEED_LIMIT_EXCEEDED" in v
            for v in result_motor.violations
        )
    ))

    # Test 9: Batas yaw rate dilanggar.
    restrictive_yaw = create_validator(
        max_yaw_rate=0.1
    )

    result_yaw = restrictive_yaw.validate(0.2)

    results.append(check(
        "Yaw rate violation detected",
        not result_yaw.feasible
        and "VEHICLE_YAW_RATE_LIMIT_EXCEEDED"
        in result_yaw.violations
    ))

    # Test 10: CW tetap feasible.
    cw_result = validator.validate(-0.2)

    results.append(check(
        "Clockwise zero-turn accepted",
        cw_result.feasible
    ))

    # Test 11: Kecepatan nol menghasilkan perintah nol.
    stationary = validator.validate(0.0)

    results.append(check(
        "Zero yaw rate accepted",
        stationary.feasible
        and all(
            c.angular_speed == 0.0
            for c in stationary.wheel_commands.values()
        )
    ))

    # Test 12: Sudut sebelumnya dapat digunakan.
    previous = {
        "FL": math.radians(-50),
        "FR": math.radians(50),
        "RL": math.radians(50),
        "RR": math.radians(-50)
    }

    result_previous = validator.validate(
        0.2,
        previous_steering_angles=previous
    )

    results.append(check(
        "Previous steering angles accepted",
        result_previous.feasible
    ))

    # Test 13: Dictionary sudut sebelumnya harus lengkap.
    try:
        validator.validate(
            0.2,
            previous_steering_angles={"FL": 0.0}
        )
        invalid_previous_rejected = False
    except ValueError:
        invalid_previous_rejected = True

    results.append(check(
        "Invalid previous steering data rejected",
        invalid_previous_rejected
    ))

    # Test 14: Yaw rate NaN harus ditolak.
    try:
        validator.validate(float("nan"))
        invalid_yaw_rejected = False
    except ValueError:
        invalid_yaw_rejected = True

    results.append(check(
        "Invalid yaw rate rejected",
        invalid_yaw_rejected
    ))

    print("-" * 65)
    print(f"Passed: {sum(results)}/{len(results)}")

    validator.print_report(validator.validate(0.2))

    if all(results):
        print("\nALL ZERO-TURN VALIDATOR TESTS PASSED!")
    else:
        print("\nSOME TESTS FAILED!")


if __name__ == "__main__":
    main()
