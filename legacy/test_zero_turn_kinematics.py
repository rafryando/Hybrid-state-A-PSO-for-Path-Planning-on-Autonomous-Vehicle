
import math

from vehicle.zero_turn_kinematics import ZeroTurnKinematics


def check(name, condition):
    if condition:
        print(f"[PASS] {name}")
        return True

    print(f"[FAIL] {name}")
    return False


def main():

    print("=" * 65)
    print("ZERO-TURN WHEEL KINEMATICS TEST")
    print("=" * 65)

    # DIMENSI ILUSTRATIF, BUKAN DIMENSI PROTOTIPE.
    L = 0.6
    W = 0.4
    R = 0.1

    yaw_rate = 0.2

    model = ZeroTurnKinematics(
        wheelbase=L,
        track_width=W,
        wheel_radius=R
    )

    results = []

    # Test 1: Semua roda tersedia.
    ccw = model.calculate(yaw_rate)

    results.append(check(
        "Four wheel commands generated",
        len(ccw) == 4
        and set(ccw.keys()) == {"FL", "FR", "RL", "RR"}
    ))

    # Test 2: Semua roda memiliki kecepatan nonzero.
    results.append(check(
        "All wheels have nonzero speed",
        all(c.linear_speed > 0 for c in ccw.values())
    ))

    # Test 3: Kecepatan roda sesuai geometri.
    expected_speed = (
        abs(yaw_rate)
        * math.hypot(L / 2, W / 2)
    )

    results.append(check(
        "Wheel linear speed calculation",
        all(
            math.isclose(
                c.linear_speed,
                expected_speed,
                abs_tol=1e-9
            )
            for c in ccw.values()
        )
    ))

    # Test 4: Kecepatan motor sesuai radius roda.
    expected_motor_speed = expected_speed / R

    results.append(check(
        "Wheel angular speed calculation",
        all(
            math.isclose(
                c.angular_speed,
                expected_motor_speed,
                abs_tol=1e-9
            )
            for c in ccw.values()
        )
    ))

    # Test 5: Kecepatan roda berbanding lurus dengan yaw rate.
    ccw_double = model.calculate(2 * yaw_rate)

    results.append(check(
        "Wheel speed scales with yaw rate",
        all(
            math.isclose(
                ccw_double[name].linear_speed,
                2 * ccw[name].linear_speed,
                abs_tol=1e-9
            )
            for name in ccw
        )
    ))

    # Test 6: CW dan CCW mempunyai besar kecepatan sama.
    cw = model.calculate(-yaw_rate)

    results.append(check(
        "CW and CCW speed magnitudes are equal",
        all(
            math.isclose(
                ccw[name].linear_speed,
                cw[name].linear_speed,
                abs_tol=1e-9
            )
            for name in ccw
        )
    ))

    # Test 7: Arah vektor kecepatan CW berlawanan dengan CCW.
    results.append(check(
        "CW wheel velocity directions are reversed",
        all(
            math.isclose(
                ccw[name].vx,
                -cw[name].vx,
                abs_tol=1e-9
            )
            and math.isclose(
                ccw[name].vy,
                -cw[name].vy,
                abs_tol=1e-9
            )
            for name in ccw
        )
    ))

    # Test 8: Kecepatan roda nol ketika yaw rate nol.
    stationary = model.calculate(0.0)

    results.append(check(
        "Zero yaw rate produces zero wheel speed",
        all(
            c.linear_speed == 0.0
            and c.angular_speed == 0.0
            and c.steering_angle is None
            for c in stationary.values()
        )
    ))

    # Test 9: Semua steering angle terdefinisi saat rotasi.
    results.append(check(
        "Steering angles are defined during rotation",
        all(
            c.steering_angle is not None
            for c in ccw.values()
        )
    ))

    # Test 10: Sudut steering sesuai arah vektor roda.
    results.append(check(
        "Steering angle matches wheel velocity",
        all(
            math.isclose(
                math.cos(c.steering_angle),
                c.vx / c.linear_speed,
                abs_tol=1e-9
            )
            and math.isclose(
                math.sin(c.steering_angle),
                c.vy / c.linear_speed,
                abs_tol=1e-9
            )
            for c in ccw.values()
        )
    ))

    # Test 11: Invalid wheelbase ditolak.
    try:
        ZeroTurnKinematics(0, W, R)
        invalid_rejected = False
    except ValueError:
        invalid_rejected = True

    results.append(check(
        "Invalid vehicle geometry rejected",
        invalid_rejected
    ))

    # Test 12: Yaw rate non-finite ditolak.
    try:
        model.calculate(float("nan"))
        invalid_rate_rejected = False
    except ValueError:
        invalid_rate_rejected = True

    results.append(check(
        "Invalid yaw rate rejected",
        invalid_rate_rejected
    ))

    print("-" * 65)
    print(f"Passed: {sum(results)}/{len(results)}")

    model.print_report(ccw)

    if all(results):
        print("\nALL ZERO-TURN KINEMATICS TESTS PASSED!")
    else:
        print("\nSOME TESTS FAILED!")


if __name__ == "__main__":
    main()
