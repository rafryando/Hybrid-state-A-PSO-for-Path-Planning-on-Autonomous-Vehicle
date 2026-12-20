
import matplotlib

matplotlib.use("Agg")

import numpy as np
import matplotlib.pyplot as plt

from pathlib import Path

from environment.campus_data import CampusData
from visualize_campus_map import (
    get_display_grid,
    visualize_campus_map
)


HERE = Path(__file__).resolve().parent

MAP_PATH = HERE / "campus_map.pgm"
NODES_PATH = HERE / "campus_nodes.json"


def load_test_data():
    return CampusData.load(
        map_path=MAP_PATH,
        nodes_path=NODES_PATH
    )


def test_all_checkpoints_inside_map():

    campus = load_test_data()
    environment = campus.environment

    for checkpoint in campus.checkpoints.values():

        col, row = environment.world_to_grid(
            checkpoint.x,
            checkpoint.y
        )

        assert 0 <= col < environment.width, (
            f"Checkpoint {checkpoint.id}: column out of bounds"
        )

        assert 0 <= row < environment.height, (
            f"Checkpoint {checkpoint.id}: row out of bounds"
        )

    print("[PASS] All checkpoints are inside map boundaries")


def test_world_grid_round_trip():

    campus = load_test_data()
    environment = campus.environment

    resolution = environment.resolution

    max_error = resolution / np.sqrt(2)

    for checkpoint in campus.checkpoints.values():

        col, row = environment.world_to_grid(
            checkpoint.x,
            checkpoint.y
        )

        x_center, y_center = environment.grid_to_world(
            col,
            row
        )

        error = np.sqrt(
            (checkpoint.x - x_center) ** 2
            + (checkpoint.y - y_center) ** 2
        )

        assert error <= max_error + 1e-9, (
            f"Checkpoint {checkpoint.id}: "
            f"round-trip error too large: {error}"
        )

    print("[PASS] World-grid coordinate consistency")


def test_display_grid():

    campus = load_test_data()

    grid = campus.environment.get_grid()

    display_grid = get_display_grid(
        campus.environment
    )

    assert display_grid.shape == grid.shape

    assert np.all(
        np.isin(display_grid, [0.0, 0.5, 1.0])
    )

    print("[PASS] Display grid conversion")


def test_checkpoint_count_in_visualization():

    campus = load_test_data()

    fig, ax = visualize_campus_map(
        campus,
        show_labels=False,
        highlight_ids=(0, 36),
        show=False
    )

    try:

        # Collections:
        # 0 = seluruh checkpoint
        # 1 dan seterusnya = checkpoint yang di-highlight

        assert len(ax.collections) >= 1

        checkpoint_offsets = ax.collections[0].get_offsets()

        assert len(checkpoint_offsets) == len(
            campus.checkpoints
        )

        print("[PASS] All checkpoints displayed")

    finally:
        plt.close(fig)


def test_visualization_extent():

    campus = load_test_data()
    environment = campus.environment

    fig, ax = visualize_campus_map(
        campus,
        show=False
    )

    try:

        image = ax.images[0]

        expected_extent = (
            environment.origin_x,
            environment.origin_x
            + environment.width * environment.resolution,
            environment.origin_y,
            environment.origin_y
            + environment.height * environment.resolution
        )

        actual_extent = image.get_extent()

        assert np.allclose(
            actual_extent,
            expected_extent
        )

        print("[PASS] Visualization extent matches map metadata")

    finally:
        plt.close(fig)


if __name__ == "__main__":

    tests = [
        test_all_checkpoints_inside_map,
        test_world_grid_round_trip,
        test_display_grid,
        test_checkpoint_count_in_visualization,
        test_visualization_extent
    ]

    passed = 0
    failed = 0

    print("=" * 60)
    print("       CAMPUS MAP VISUALIZATION TEST")
    print("=" * 60)

    for test in tests:

        try:
            test()
            passed += 1

        except Exception as error:
            failed += 1
            print(f"[FAIL] {test.__name__}: {error}")

    print("\n" + "=" * 60)
    print("TEST SUMMARY")
    print("=" * 60)

    print(f"Passed: {passed}/{len(tests)}")
    print(f"Failed: {failed}/{len(tests)}")

    if failed == 0:
        print("\nALL CAMPUS MAP VISUALIZATION TESTS PASSED!")
    else:
        print("\nSOME TESTS FAILED!")
