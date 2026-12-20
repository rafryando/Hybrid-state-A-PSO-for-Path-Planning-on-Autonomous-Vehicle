
from pathlib import Path

from environment.campus_data import CampusData
from planning.checkpoint_validator import CheckpointValidator


HERE = Path(__file__).resolve().parent

MAP_PATH = HERE / "campus_map.pgm"
NODES_PATH = HERE / "campus_nodes.json"


def create_validator():

    campus = CampusData.load(
        map_path=MAP_PATH,
        nodes_path=NODES_PATH
    )

    validator = CheckpointValidator(
        campus_data=campus,
        vehicle_length=0.40,
        vehicle_width=0.30,
        safety_margin=0.05,
        test_orientation=0.0
    )

    return campus, validator


def test_validator_initialization():

    campus, validator = create_validator()

    assert validator.environment is campus.environment
    assert validator.collision_checker is not None

    print("[PASS] Checkpoint validator initialization")


def test_checkpoint_count():

    campus, validator = create_validator()

    results = validator.validate_all()

    assert len(results) == 55

    print("[PASS] All 55 checkpoints processed")


def test_checkpoint_zero_center():

    campus, validator = create_validator()

    result = validator.validate_checkpoint(0)

    assert result.is_center_free
    assert result.center_occupancy == 0

    print("[PASS] Checkpoint 0 center is free")


def test_checkpoint_result_structure():

    campus, validator = create_validator()

    result = validator.validate_checkpoint(0)

    assert result.checkpoint_id == 0
    assert result.description
    assert isinstance(result.is_valid, bool)

    assert result.reason in [
        "VALID",
        "OUT_OF_MAP",
        "CENTER_NOT_FREE",
        "FOOTPRINT_COLLISION"
    ]

    print("[PASS] Validation result structure")


def test_valid_invalid_partition():

    campus, validator = create_validator()

    valid = validator.get_valid_checkpoints()
    invalid = validator.get_invalid_checkpoints()

    assert len(valid) + len(invalid) == 55

    assert set(valid).isdisjoint(set(invalid))

    assert set(valid).union(set(invalid)) == set(
        campus.checkpoints.keys()
    )

    print("[PASS] Valid and invalid checkpoint partition")


def test_valid_checkpoint_consistency():

    campus, validator = create_validator()

    results = validator.validate_all()

    for checkpoint_id, result in results.items():

        if result.is_valid:

            assert result.is_center_free
            assert not result.is_footprint_collision
            assert result.center_occupancy == 0

    print("[PASS] Valid checkpoint consistency")


def test_invalid_checkpoint_consistency():

    campus, validator = create_validator()

    results = validator.validate_all()

    for checkpoint_id, result in results.items():

        if not result.is_valid:

            assert result.reason != "VALID"

            if result.reason == "CENTER_NOT_FREE":
                assert not result.is_center_free

            elif result.reason == "FOOTPRINT_COLLISION":
                assert result.is_center_free
                assert result.is_footprint_collision

    print("[PASS] Invalid checkpoint consistency")


def test_unknown_checkpoint():

    campus, validator = create_validator()

    try:
        validator.validate_checkpoint(999)

    except KeyError:
        print("[PASS] Unknown checkpoint handled correctly")

    else:
        raise AssertionError(
            "Unknown checkpoint should raise KeyError"
        )


if __name__ == "__main__":

    tests = [
        test_validator_initialization,
        test_checkpoint_count,
        test_checkpoint_zero_center,
        test_checkpoint_result_structure,
        test_valid_invalid_partition,
        test_valid_checkpoint_consistency,
        test_invalid_checkpoint_consistency,
        test_unknown_checkpoint
    ]

    passed = 0
    failed = 0

    print("=" * 65)
    print("       CHECKPOINT VALIDATOR TEST")
    print("=" * 65)

    for test in tests:

        try:
            test()
            passed += 1

        except Exception as error:
            failed += 1

            print(
                f"[FAIL] {test.__name__}: {error}"
            )

    print("\n" + "=" * 65)
    print("TEST SUMMARY")
    print("=" * 65)

    print(f"Passed: {passed}/{len(tests)}")
    print(f"Failed: {failed}/{len(tests)}")

    if failed == 0:
        print("\nALL CHECKPOINT VALIDATOR TESTS PASSED!")

    else:
        print("\nSOME TESTS FAILED!")
