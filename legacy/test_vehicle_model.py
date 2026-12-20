
import math

from vehicle.vehicle_model import VehicleModel


def test_vehicle_model():

    # ILLUSTRATIVE PARAMETERS ONLY
    # NOT ACTUAL VEHICLE SPECIFICATIONS

    model = VehicleModel(
        wheelbase=0.6,
        track_width=0.5,
        wheel_radius=0.1,
        max_steering_angle=math.radians(90),
        max_steering_rate=2.0,
        max_wheel_angular_speed=12.0
    )

    # =====================================
    # TEST 1: STRAIGHT MOTION
    # =====================================

    result = model.evaluate_motion(
        u=1.0,
        v=0.0,
        r=0.0
    )

    assert result["feasible"]

    print("[PASS] Integrated straight motion")

    # =====================================
    # TEST 2: EQUIVALENT STEERING
    # =====================================

    angle, speed = (
        model.wheels.select_steering_representation(
            vx=-1.0,
            vy=0.0,
            previous_angle=0.0,
            max_steering_angle=math.radians(90)
        )
    )

    assert abs(angle) < 1e-6
    assert speed < 0

    print("[PASS] Equivalent steering representation")

    # =====================================
    # TEST 3: STEERING LIMIT
    # =====================================

    result = model.evaluate_motion(
        u=0.0,
        v=1.0,
        r=0.0
    )

    assert result["feasible"]

    print("[PASS] Steering limit evaluation")

    # =====================================
    # TEST 4: WHEEL SPEED LIMIT
    # =====================================

    result = model.evaluate_motion(
        u=2.0,
        v=0.0,
        r=0.0
    )

    assert not result["feasible"]

    print("[PASS] Wheel speed violation evaluation")

    # =====================================
    # TEST 5: STEERING RATE
    # =====================================

    previous_angles = {
        "FL": 0.0,
        "FR": 0.0,
        "RL": 0.0,
        "RR": 0.0
    }

    result = model.evaluate_motion(
        u=0.0,
        v=1.0,
        r=0.0,
        previous_angles=previous_angles,
        dt=0.1
    )

    assert not result["feasible"]

    print("[PASS] Steering rate violation evaluation")

    # =====================================
    # TEST 6: BODY POSE UPDATE
    # =====================================

    x, y, theta = model.update_pose(
        x=0.0,
        y=0.0,
        theta=0.0,
        u=1.0,
        v=0.0,
        r=0.0,
        dt=1.0
    )

    assert abs(x - 1.0) < 1e-6
    assert abs(y) < 1e-6
    assert abs(theta) < 1e-6

    print("[PASS] Integrated body pose update")

    print("\nAll integrated vehicle model tests passed!")


if __name__ == "__main__":
    test_vehicle_model()
