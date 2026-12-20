
import matplotlib
matplotlib.use("Agg")

import math
import numpy as np
import matplotlib.pyplot as plt

from matplotlib.patches import Polygon

from environment.map import EnvironmentMap
from planning.state import VehicleState
from planning.hybrid_astar import HybridAStar
from planning.collision_checker import CollisionChecker

from visualize_hybrid_astar import (
    extract_state,
    get_vehicle_corners,
    get_occupancy_display_grid,
    select_footprint_indices,
    visualize_hybrid_astar
)


# =====================================================
# TEST CONFIGURATION
# =====================================================

MAP_WIDTH = 60
MAP_HEIGHT = 40
MAP_RESOLUTION = 0.1

VEHICLE_LENGTH = 0.4
VEHICLE_WIDTH = 0.3
SAFETY_MARGIN = 0.05


# =====================================================
# TEST ENVIRONMENT
# =====================================================

def create_test_environment():

    environment = EnvironmentMap(
        width=MAP_WIDTH,
        height=MAP_HEIGHT,
        resolution=MAP_RESOLUTION,
        origin_x=0.0,
        origin_y=0.0
    )

    environment.add_obstacle(
        22, 8, 28, 12
    )

    return environment


# =====================================================
# TEST PATH GENERATOR
# =====================================================

def create_test_path():

    environment = create_test_environment()

    collision_checker = CollisionChecker(
        environment=environment,
        vehicle_length=VEHICLE_LENGTH,
        vehicle_width=VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN
    )

    planner = HybridAStar(
        collision_checker=collision_checker,
        collision_check_step=MAP_RESOLUTION / 2.0,
        max_iterations=10000
    )

    start = VehicleState(
        x=1.0,
        y=1.0,
        theta=0.0
    )

    goal = VehicleState(
        x=4.0,
        y=1.5,
        theta=0.0
    )

    path = planner.search(start, goal)

    if path is None:
        raise RuntimeError(
            "Test path could not be generated."
        )

    return environment, path, start, goal


# =====================================================
# TEST 1: STATE EXTRACTION
# =====================================================

def test_extract_state():

    state = VehicleState(
        x=1.0,
        y=2.0,
        theta=0.5
    )

    result = extract_state(state)

    assert result is state

    print("[PASS] State extraction")


# =====================================================
# TEST 2: VEHICLE FOOTPRINT GEOMETRY
# =====================================================

def test_vehicle_footprint_geometry():

    state = VehicleState(
        x=1.0,
        y=1.0,
        theta=0.0
    )

    corners = get_vehicle_corners(
        state,
        VEHICLE_LENGTH,
        VEHICLE_WIDTH
    )

    assert corners.shape == (4, 2)

    expected = np.array([
        [1.2, 1.15],
        [1.2, 0.85],
        [0.8, 0.85],
        [0.8, 1.15]
    ])

    assert np.allclose(corners, expected)

    # Periksa panjang kendaraan.
    length = np.linalg.norm(
        corners[0] - corners[3]
    )

    # Periksa lebar kendaraan.
    width = np.linalg.norm(
        corners[0] - corners[1]
    )

    assert math.isclose(
        length,
        VEHICLE_LENGTH,
        rel_tol=1e-9
    )

    assert math.isclose(
        width,
        VEHICLE_WIDTH,
        rel_tol=1e-9
    )

    print("[PASS] Vehicle footprint geometry")


# =====================================================
# TEST 3: ROTATED FOOTPRINT
# =====================================================

def test_rotated_footprint():

    state = VehicleState(
        x=1.0,
        y=1.0,
        theta=math.pi / 2.0
    )

    corners = get_vehicle_corners(
        state,
        VEHICLE_LENGTH,
        VEHICLE_WIDTH
    )

    assert corners.shape == (4, 2)

    x_range = (
        np.max(corners[:, 0])
        - np.min(corners[:, 0])
    )

    y_range = (
        np.max(corners[:, 1])
        - np.min(corners[:, 1])
    )

    assert math.isclose(
        x_range,
        VEHICLE_WIDTH,
        abs_tol=1e-9
    )

    assert math.isclose(
        y_range,
        VEHICLE_LENGTH,
        abs_tol=1e-9
    )

    print("[PASS] Rotated vehicle footprint")


# =====================================================
# TEST 4: OCCUPANCY GRID CONVERSION
# =====================================================

def test_occupancy_display_grid():

    environment = create_test_environment()

    display_grid = get_occupancy_display_grid(
        environment
    )

    assert display_grid.shape == (
        MAP_HEIGHT,
        MAP_WIDTH
    )

    assert np.any(display_grid == 0)
    assert np.any(display_grid == 1)

    assert set(
        np.unique(display_grid)
    ).issubset({0, 1, 2})

    print("[PASS] Occupancy grid conversion")


# =====================================================
# TEST 5: FOOTPRINT INDEX SELECTION
# =====================================================

def test_footprint_indices():

    indices = select_footprint_indices(
        path_length=10,
        max_footprints=5
    )

    assert len(indices) <= 5

    assert indices[0] == 0
    assert indices[-1] == 9

    assert select_footprint_indices(0) == []

    print("[PASS] Footprint index selection")


# =====================================================
# TEST 6: HYBRID A* VISUALIZATION
# =====================================================

def test_visualization():

    environment, path, start, goal = create_test_path()

    fig = None

    try:

        fig, ax = visualize_hybrid_astar(
            environment=environment,
            path=path,
            start=start,
            goal=goal,
            vehicle_length=VEHICLE_LENGTH,
            vehicle_width=VEHICLE_WIDTH,
            safety_margin=SAFETY_MARGIN,
            max_footprints=7,
            show=False
        )

        # ---------------------------------------------
        # Check occupancy grid
        # ---------------------------------------------

        assert len(ax.images) == 1

        # ---------------------------------------------
        # Check path line
        # ---------------------------------------------

        assert len(ax.lines) >= 3

        path_line = ax.lines[0]

        path_x_data = np.asarray(
            path_line.get_xdata()
        )

        path_y_data = np.asarray(
            path_line.get_ydata()
        )

        assert path_x_data.size == len(path)
        assert path_y_data.size == len(path)

        # ---------------------------------------------
        # Check vehicle footprint
        # ---------------------------------------------

        assert len(ax.patches) >= 1

        footprint = ax.patches[0]

        # Pastikan objek adalah Polygon.
        assert isinstance(footprint, Polygon)

        # Ambil koordinat footprint.
        footprint_coordinates = np.asarray(
            footprint.get_xy()
        )

        # Empat sudut + satu titik penutup polygon.
        assert footprint_coordinates.shape[0] >= 4

        assert footprint_coordinates.shape[1] == 2

        # ---------------------------------------------
        # Check start and goal
        # ---------------------------------------------

        assert math.isclose(
            float(ax.lines[1].get_xdata()[0]),
            start.x
        )

        assert math.isclose(
            float(ax.lines[1].get_ydata()[0]),
            start.y
        )

        print("[PASS] Hybrid A* visualization")

    finally:

        if fig is not None:
            plt.close(fig)


# =====================================================
# TEST 7: INVALID PATH HANDLING
# =====================================================

def test_invalid_path():

    environment = create_test_environment()

    try:

        visualize_hybrid_astar(
            environment=environment,
            path=None,
            show=False
        )

    except ValueError:

        print("[PASS] Invalid path handling")
        return

    raise AssertionError(
        "Invalid path should raise ValueError."
    )


# =====================================================
# MAIN TEST EXECUTION
# =====================================================

if __name__ == "__main__":

    print("=" * 50)
    print("HYBRID A* VISUALIZATION TEST")
    print("=" * 50)

    tests = [
        test_extract_state,
        test_vehicle_footprint_geometry,
        test_rotated_footprint,
        test_occupancy_display_grid,
        test_footprint_indices,
        test_visualization,
        test_invalid_path
    ]

    passed = 0
    failed = 0

    for test in tests:

        try:

            test()
            passed += 1

        except Exception as error:

            failed += 1

            print(f"[FAIL] {test.__name__}")
            print(f"       Error: {error}")

    # ---------------------------------------------
    # TEST SUMMARY
    # ---------------------------------------------

    print("\n" + "=" * 50)
    print("TEST SUMMARY")
    print("=" * 50)

    print(f"Passed : {passed}/{len(tests)}")
    print(f"Failed : {failed}/{len(tests)}")

    if failed == 0:

        print(
            "\nALL VISUALIZATION TESTS PASSED!"
        )

    else:

        print(
            "\nSOME VISUALIZATION TESTS FAILED!"
        )
