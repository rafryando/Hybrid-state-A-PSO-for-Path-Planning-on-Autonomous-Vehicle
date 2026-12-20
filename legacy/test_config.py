
import config


def test_environment_config():
    assert config.MAP_WIDTH > 0
    assert config.MAP_HEIGHT > 0
    assert config.GRID_RESOLUTION > 0

    print("[PASS] Environment configuration")


def test_temporary_parameters():
    assert config.USE_TEMPORARY_VEHICLE_PARAMETERS

    assert config.SIM_VEHICLE_LENGTH > 0
    assert config.SIM_VEHICLE_WIDTH > 0

    assert config.SIM_WHEELBASE > 0
    assert config.SIM_TRACK_WIDTH > 0
    assert config.SIM_WHEEL_RADIUS > 0

    print("[PASS] Temporary vehicle geometry")


def test_vehicle_constraints():
    assert config.SIM_MAX_STEERING_ANGLE > 0
    assert config.SIM_MAX_STEERING_RATE > 0

    assert config.SIM_MAX_WHEEL_SPEED > 0
    assert config.SIM_MAX_YAW_RATE > 0

    assert config.SIM_MAX_TRANSLATIONAL_SPEED > 0

    print("[PASS] Temporary vehicle constraints")


def test_simulation_timing():
    assert config.SIMULATION_DT > 0

    print("[PASS] Simulation timing")


def test_parameter_status():
    assert config.PARAMETER_STATUS == "PROVISIONAL_SIMULATION"

    print("[PASS] Parameter status")


if __name__ == "__main__":

    print("=" * 55)
    print("CONFIGURATION TEST")
    print("=" * 55)

    tests = [
        test_environment_config,
        test_temporary_parameters,
        test_vehicle_constraints,
        test_simulation_timing,
        test_parameter_status
    ]

    for test in tests:
        test()

    print("-" * 55)
    print(f"Passed: {len(tests)}/{len(tests)}")
    print("ALL CONFIGURATION TESTS PASSED!")
