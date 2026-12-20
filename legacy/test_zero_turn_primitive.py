
import math

from planning.state import VehicleState
from planning.motion_primitives import MotionPrimitiveGenerator


def angle_error(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def run_test(name, condition):
    if condition:
        print(f"[PASS] {name}")
        return True

    print(f"[FAIL] {name}")
    return False


def main():
    print("=" * 55)
    print("ZERO-TURN MOTION PRIMITIVE TEST")
    print("=" * 55)

    generator = MotionPrimitiveGenerator(
        speed=0.5,
        duration=1.0,
        rotation_rate=math.radians(30)
    )

    start = VehicleState(
        x=2.0,
        y=3.0,
        theta=0.0
    )

    primitives = {
        primitive.name: primitive
        for primitive in generator.primitives
    }

    results = []

    # Test 1: Zero-turn primitives tersedia.
    results.append(run_test(
        "Zero-turn primitives generated",
        "zero_turn_ccw" in primitives
        and "zero_turn_cw" in primitives
    ))

    # Test 2: CCW mempertahankan posisi.
    ccw = generator.generate_successor(
        start,
        primitives["zero_turn_ccw"]
    )

    results.append(run_test(
        "CCW position remains unchanged",
        math.isclose(ccw.x, start.x, abs_tol=1e-9)
        and math.isclose(ccw.y, start.y, abs_tol=1e-9)
    ))

    # Test 3: CCW mengubah orientasi positif.
    results.append(run_test(
        "CCW orientation increases",
        ccw.theta > start.theta
    ))

    # Test 4: CW mempertahankan posisi.
    cw = generator.generate_successor(
        start,
        primitives["zero_turn_cw"]
    )

    results.append(run_test(
        "CW position remains unchanged",
        math.isclose(cw.x, start.x, abs_tol=1e-9)
        and math.isclose(cw.y, start.y, abs_tol=1e-9)
    ))

    # Test 5: CW mengubah orientasi negatif.
    results.append(run_test(
        "CW orientation decreases",
        cw.theta < start.theta
    ))

    # Test 6: Besar rotasi sesuai omega * duration.
    expected_angle = math.radians(30)

    results.append(run_test(
        "CCW rotation magnitude",
        math.isclose(
            angle_error(ccw.theta, start.theta),
            expected_angle,
            abs_tol=1e-9
        )
    ))

    # Test 7: Reverse tetap bekerja.
    reverse = generator.generate_successor(
        start,
        primitives["reverse"]
    )

    results.append(run_test(
        "Reverse primitive preserved",
        math.isclose(reverse.x, 1.5, abs_tol=1e-9)
        and math.isclose(reverse.y, 3.0, abs_tol=1e-9)
    ))

    # Test 8: Crab-left tetap bekerja.
    crab = generator.generate_successor(
        start,
        primitives["crab_left"]
    )

    results.append(run_test(
        "Crab-left primitive preserved",
        math.isclose(crab.x, 2.0, abs_tol=1e-9)
        and math.isclose(crab.y, 3.5, abs_tol=1e-9)
    ))

    # Test 9: Seluruh primitive menghasilkan successor.
    successors = generator.generate_all_successors(start)

    results.append(run_test(
        "All successors generated",
        len(successors) == 6
    ))

    # Test 10: Rotasi 360 derajat kembali ke orientasi awal.
    full_rotation = VehicleState(
        x=0.0,
        y=0.0,
        theta=0.0
    )

    rotation_primitive = type(primitives["zero_turn_ccw"])(
        name="full_rotation",
        direction="zero_turn_ccw",
        speed=0.0,
        duration=12.0,
        angular_velocity=2 * math.pi / 12.0
    )

    rotated = generator.generate_successor(
        full_rotation,
        rotation_primitive
    )

    results.append(run_test(
        "Full rotation returns to initial orientation",
        angle_error(rotated.theta, 0.0) < 1e-9
    ))

    print("-" * 55)
    print(f"Passed: {sum(results)}/{len(results)}")

    if all(results):
        print("ALL ZERO-TURN PRIMITIVE TESTS PASSED!")
    else:
        print("SOME TESTS FAILED!")


if __name__ == "__main__":
    main()
