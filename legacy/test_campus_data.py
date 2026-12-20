
from pathlib import Path

from environment.campus_data import CampusData


HERE = Path(__file__).resolve().parent

MAP_PATH = HERE / "campus_map.pgm"
NODES_PATH = HERE / "campus_nodes.json"


def test_file_existence():
    assert MAP_PATH.exists(), "campus_map.pgm tidak ditemukan"
    assert NODES_PATH.exists(), "campus_nodes.json tidak ditemukan"

    print("[PASS] Map dan nodes file ditemukan")


def test_load_campus_data():
    campus = CampusData.load(
        map_path=MAP_PATH,
        nodes_path=NODES_PATH
    )

    environment = campus.environment

    assert environment is not None
    assert len(campus.checkpoints) == 55

    assert environment.width == 1697
    assert environment.height == 2343

    assert abs(environment.resolution - 0.5) < 1e-9

    print("[PASS] Campus data berhasil dimuat")
    print(f"       Map size : {environment.width} x {environment.height}")
    print(f"       Resolution: {environment.resolution} m")
    print(f"       Checkpoints: {len(campus.checkpoints)}")


def test_map_origin():
    campus = CampusData.load(MAP_PATH, NODES_PATH)

    environment = campus.environment

    assert abs(environment.origin_x - (-363.4422)) < 1e-6
    assert abs(environment.origin_y - (-147.1297)) < 1e-6

    print("[PASS] Map origin sesuai metadata")


def test_checkpoint_zero():
    campus = CampusData.load(MAP_PATH, NODES_PATH)

    checkpoint = campus.get_checkpoint(0)

    assert abs(checkpoint.x - (-32.289)) < 1e-3
    assert abs(checkpoint.y - 205.546) < 1e-3

    assert checkpoint.description

    print("[PASS] Checkpoint ID 0 berhasil dibaca")
    print(f"       Name: {checkpoint.description}")
    print(f"       X: {checkpoint.x:.3f} m")
    print(f"       Y: {checkpoint.y:.3f} m")


def test_checkpoint_electrical_engineering():
    campus = CampusData.load(MAP_PATH, NODES_PATH)

    checkpoint = campus.get_checkpoint(36)

    assert abs(checkpoint.x - (-149.139)) < 1e-3
    assert abs(checkpoint.y - 207.177) < 1e-3

    print("[PASS] Checkpoint Teknik Elektro berhasil dibaca")
    print(f"       Name: {checkpoint.description}")
    print(f"       X: {checkpoint.x:.3f} m")
    print(f"       Y: {checkpoint.y:.3f} m")


def test_checkpoint_grid_conversion():
    campus = CampusData.load(MAP_PATH, NODES_PATH)

    col, row = campus.get_checkpoint_grid(0)

    assert 0 <= col < campus.environment.width
    assert 0 <= row < campus.environment.height

    print("[PASS] Checkpoint berhasil dikonversi ke grid")
    print(f"       Grid column: {col}")
    print(f"       Grid row: {row}")


def test_checkpoint_occupancy():
    campus = CampusData.load(MAP_PATH, NODES_PATH)

    occupancy = campus.get_checkpoint_occupancy(0)

    assert occupancy == 0, (
        f"Checkpoint 0 tidak berada pada free cell: {occupancy}"
    )

    print("[PASS] Checkpoint 0 berada pada free cell")


def test_invalid_checkpoint():
    campus = CampusData.load(MAP_PATH, NODES_PATH)

    try:
        campus.get_checkpoint(999)
    except KeyError:
        print("[PASS] Invalid checkpoint ditangani dengan benar")
    else:
        raise AssertionError(
            "Seharusnya checkpoint yang tidak tersedia menghasilkan KeyError"
        )


if __name__ == "__main__":

    tests = [
        test_file_existence,
        test_load_campus_data,
        test_map_origin,
        test_checkpoint_zero,
        test_checkpoint_electrical_engineering,
        test_checkpoint_grid_conversion,
        test_checkpoint_occupancy,
        test_invalid_checkpoint
    ]

    passed = 0
    failed = 0

    print("=" * 55)
    print("       CAMPUS DATA INTEGRATION TEST")
    print("=" * 55)

    for test in tests:
        try:
            test()
            passed += 1
        except Exception as error:
            failed += 1
            print(f"[FAIL] {test.__name__}: {error}")

    print("\n" + "=" * 55)
    print("TEST SUMMARY")
    print("=" * 55)
    print(f"Passed: {passed}/{len(tests)}")
    print(f"Failed: {failed}/{len(tests)}")

    if failed == 0:
        print("\nALL CAMPUS DATA TESTS PASSED!")
    else:
        print("\nSOME TESTS FAILED!")
