
from pathlib import Path

from environment.map import EnvironmentMap


# ============================================================
# 1. PROJECT CONFIGURATION
# ============================================================

BASE_DIR = Path(__file__).resolve().parent

# Campus map file location
PGM_PATH = (
    BASE_DIR
    / "campus_map.pgm"
)

# Map metadata from campus_map.yaml
RESOLUTION = 0.5

ORIGIN_X = -363.4422
ORIGIN_Y = -147.1297

NEGATE = 0
OCCUPIED_THRESH = 0.65
FREE_THRESH = 0.196


# ============================================================
# 2. MAP LOADER TEST
# ============================================================

def test_map_loader():

    print("\n========================================")
    print("       CAMPUS MAP LOADER TEST")
    print("========================================")

    # Check PGM file existence
    print("\n[1] Checking map file...")

    if not PGM_PATH.exists():
        raise FileNotFoundError(
            f"\nCampus map tidak ditemukan!\n"
            f"Lokasi yang dicari:\n{PGM_PATH}"
        )

    print(f"[PASS] Map file found: {PGM_PATH}")

    # Load occupancy grid
    print("\n[2] Loading occupancy grid...")

    env = EnvironmentMap.from_pgm(
        pgm_path=PGM_PATH,
        resolution=RESOLUTION,
        origin_x=ORIGIN_X,
        origin_y=ORIGIN_Y,
        negate=NEGATE,
        occupied_thresh=OCCUPIED_THRESH,
        free_thresh=FREE_THRESH
    )

    print("[PASS] Occupancy grid loaded")

    # Check map dimensions
    print("\n[3] Checking map dimensions...")

    print(f"Width      : {env.width} pixels")
    print(f"Height     : {env.height} pixels")
    print(f"Resolution : {env.resolution} m/pixel")

    assert env.width == 1697, "Incorrect map width"
    assert env.height == 2343, "Incorrect map height"
    assert env.resolution == 0.5, "Incorrect map resolution"

    print("[PASS] Map dimensions")

    # Check occupancy classification
    print("\n[4] Checking occupancy classification...")

    grid = env.get_grid()

    occupied = int((grid == 1).sum())
    free = int((grid == 0).sum())
    unknown = int((grid == -1).sum())

    total = occupied + free + unknown

    print(f"Occupied : {occupied}")
    print(f"Free     : {free}")
    print(f"Unknown  : {unknown}")
    print(f"Total    : {total}")

    assert total == env.width * env.height
    assert occupied > 0
    assert free > 0

    print("[PASS] Occupancy classification")

    # Check world-to-grid conversion
    print("\n[5] Checking world-to-grid conversion...")

    # Checkpoint node 0: Fakultas Teknik
    world_x = -32.289
    world_y = 205.546

    col, row = env.world_to_grid(
        world_x,
        world_y
    )

    print(f"World coordinate : ({world_x}, {world_y})")
    print(f"Grid coordinate  : ({col}, {row})")

    assert 0 <= col < env.width
    assert 0 <= row < env.height

    print("[PASS] World-to-grid conversion")

    # Check grid-to-world conversion
    print("\n[6] Checking grid-to-world conversion...")

    x_back, y_back = env.grid_to_world(
        col,
        row
    )

    print(f"Original coordinate : ({world_x}, {world_y})")
    print(f"Cell center         : ({x_back:.3f}, {y_back:.3f})")

    # Error must not exceed half a cell resolution.
    tolerance = RESOLUTION / 2

    assert abs(x_back - world_x) <= tolerance
    assert abs(y_back - world_y) <= tolerance

    print("[PASS] Grid-to-world conversion")

    # Check occupancy query
    print("\n[7] Checking occupancy query...")

    occupancy = env.get_occupancy(col, row)

    print(f"Checkpoint occupancy value: {occupancy}")

    assert occupancy in (-1, 0, 1)

    print("[PASS] Occupancy query")

    # Check out-of-bounds handling
    print("\n[8] Checking map boundary...")

    assert env.is_occupied(-1, 0)
    assert env.is_occupied(env.width, 0)
    assert env.is_occupied(0, -1)
    assert env.is_occupied(0, env.height)

    print("[PASS] Out-of-bounds handling")

    # Final result
    print("\n========================================")
    print("       ALL MAP LOADER TESTS PASSED")
    print("========================================")


# ============================================================
# 3. MAIN EXECUTION
# ============================================================

if __name__ == "__main__":
    test_map_loader()
