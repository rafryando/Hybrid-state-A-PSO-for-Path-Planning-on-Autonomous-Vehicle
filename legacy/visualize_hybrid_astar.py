
import math

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon


def extract_state(path_item):
    """
    Mengambil VehicleState dari sebuah elemen path.

    Path dapat berisi:
    - HybridAStarNode
    - VehicleState
    """
    if hasattr(path_item, "state"):
        return path_item.state

    return path_item


def get_vehicle_corners(state, vehicle_length, vehicle_width):
    """
    Menghitung empat sudut footprint kendaraan
    berdasarkan posisi dan orientasi kendaraan.

    State:
        x, y     : posisi kendaraan (m)
        theta    : orientasi kendaraan (rad)

    Returns:
        numpy array berukuran (4, 2)
    """

    half_length = vehicle_length / 2.0
    half_width = vehicle_width / 2.0

    # Sudut lokal terhadap pusat kendaraan
    local_corners = [
        (half_length, half_width),
        (half_length, -half_width),
        (-half_length, -half_width),
        (-half_length, half_width),
    ]

    cos_theta = math.cos(state.theta)
    sin_theta = math.sin(state.theta)

    world_corners = []

    for local_x, local_y in local_corners:

        world_x = (
            state.x
            + local_x * cos_theta
            - local_y * sin_theta
        )

        world_y = (
            state.y
            + local_x * sin_theta
            + local_y * cos_theta
        )

        world_corners.append((world_x, world_y))

    return np.array(world_corners)


def get_occupancy_display_grid(environment):
    """
    Mengubah occupancy grid menjadi tiga kelas visual:

        0 = Free
        1 = Occupied
        2 = Unknown

    Unknown tetap ditampilkan berbeda karena
    CollisionChecker memperlakukannya sebagai collision.
    """

    grid = np.asarray(environment.get_grid())

    display_grid = np.zeros(grid.shape, dtype=np.uint8)

    display_grid[grid == 1] = 1
    display_grid[grid == -1] = 2

    return display_grid


def select_footprint_indices(path_length, max_footprints=7):
    """
    Memilih indeks state yang akan ditampilkan
    sebagai footprint kendaraan.

    Footprint mencakup awal, tengah, dan akhir jalur.
    """

    if path_length <= 0:
        return []

    count = min(path_length, max_footprints)

    indices = np.linspace(
        0,
        path_length - 1,
        count,
        dtype=int
    )

    return sorted(set(indices.tolist()))


def visualize_hybrid_astar(
    environment,
    path,
    start=None,
    goal=None,
    vehicle_length=0.4,
    vehicle_width=0.3,
    safety_margin=0.0,
    max_footprints=7,
    show=True,
    title="Hybrid A* Path Planning"
):
    """
    Visualisasi hasil Hybrid A* pada occupancy grid.

    Parameters
    ----------
    environment:
        Objek EnvironmentMap.

    path:
        Hasil pencarian Hybrid A*.

    start:
        VehicleState posisi awal.

    goal:
        VehicleState posisi tujuan.

    vehicle_length:
        Panjang kendaraan dalam meter.

    vehicle_width:
        Lebar kendaraan dalam meter.

    safety_margin:
        Margin tambahan footprint dalam meter.

    max_footprints:
        Jumlah maksimum footprint yang ditampilkan.

    show:
        Jika True, tampilkan plot.

    Returns
    -------
    fig, ax
    """

    if path is None or len(path) == 0:
        raise ValueError("Path kosong atau tidak ditemukan.")

    if vehicle_length <= 0 or vehicle_width <= 0:
        raise ValueError(
            "Dimensi kendaraan harus lebih besar dari nol."
        )

    if safety_margin < 0:
        raise ValueError(
            "Safety margin tidak boleh negatif."
        )

    states = [extract_state(item) for item in path]

    if start is None:
        start = states[0]

    if goal is None:
        goal = states[-1]

    # -------------------------------------------------
    # 1. Ambil occupancy grid
    # -------------------------------------------------

    display_grid = get_occupancy_display_grid(environment)

    height, width = display_grid.shape

    resolution = environment.resolution
    origin_x = environment.origin_x
    origin_y = environment.origin_y

    extent = (
    float(origin_x),
    float(origin_x + width * resolution),
    float(origin_y),
    float(origin_y + height * resolution)
)

    # -------------------------------------------------
    # 2. Buat figure
    # -------------------------------------------------

    fig, ax = plt.subplots(figsize=(12, 9))

    occupancy_cmap = ListedColormap([
        "white",       # Free
        "black",       # Occupied
        "lightgray"    # Unknown
    ])

    ax.imshow(
        display_grid,
        cmap=occupancy_cmap,
        vmin=0,
        vmax=2,
        origin="lower",
        extent=extent,
        interpolation="nearest"
    )

    # -------------------------------------------------
    # 3. Plot jalur Hybrid A*
    # -------------------------------------------------

    path_x = [state.x for state in states]
    path_y = [state.y for state in states]

    ax.plot(
        path_x,
        path_y,
        color="blue",
        linewidth=2.0,
        marker="o",
        markersize=3,
        label="Hybrid A* Path",
        zorder=4
    )

    # -------------------------------------------------
    # 4. Plot start dan goal
    # -------------------------------------------------

    ax.scatter(
        start.x,
        start.y,
        color="green",
        marker="o",
        s=110,
        edgecolors="black",
        label="Start",
        zorder=6
    )

    ax.scatter(
        goal.x,
        goal.y,
        color="red",
        marker="*",
        s=180,
        edgecolors="black",
        label="Goal",
        zorder=6
    )

    # -------------------------------------------------
    # 5. Plot vehicle footprint
    # -------------------------------------------------

    footprint_length = vehicle_length + 2.0 * safety_margin
    footprint_width = vehicle_width + 2.0 * safety_margin

    footprint_indices = select_footprint_indices(
        len(states),
        max_footprints
    )

    for position, index in enumerate(footprint_indices):

        state = states[index]

        corners = get_vehicle_corners(
            state,
            footprint_length,
            footprint_width
        )

        footprint = Polygon(
            corners,
            closed=True,
            facecolor="orange",
            edgecolor="darkorange",
            alpha=0.25,
            linewidth=1.5,
            zorder=3
        )

        ax.add_patch(footprint)

        # Tandai pusat kendaraan
        ax.plot(
            state.x,
            state.y,
            marker=".",
            color="darkorange",
            markersize=5,
            zorder=5
        )

    # -------------------------------------------------
    # 6. Informasi visualisasi
    # -------------------------------------------------

    info_text = (
        f"Path nodes       : {len(states)}\n"
        f"Vehicle length   : {vehicle_length:.2f} m\n"
        f"Vehicle width    : {vehicle_width:.2f} m\n"
        f"Safety margin    : {safety_margin:.2f} m"
    )

    ax.text(
        0.02,
        0.98,
        info_text,
        transform=ax.transAxes,
        verticalalignment="top",
        horizontalalignment="left",
        fontsize=9,
        bbox=dict(
            boxstyle="round",
            facecolor="white",
            alpha=0.85
        ),
        zorder=10
    )

    # -------------------------------------------------
    # 7. Pengaturan tampilan
    # -------------------------------------------------

    ax.set_title(title, fontsize=14)
    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")

    ax.set_aspect("equal", adjustable="box")

    ax.set_xlim(extent[0], extent[1])
    ax.set_ylim(extent[2], extent[3])

    ax.grid(
        True,
        linestyle="--",
        linewidth=0.4,
        alpha=0.3
    )

    ax.legend(loc="upper right")

    plt.tight_layout()

    if show:
        plt.show()

    return fig, ax


# =====================================================
# DEMO PROGRAM
# =====================================================

if __name__ == "__main__":

    from environment.map import EnvironmentMap
    from planning.state import VehicleState
    from planning.hybrid_astar import HybridAStar
    from planning.collision_checker import CollisionChecker

    print("=" * 50)
    print("HYBRID A* VISUALIZATION")
    print("=" * 50)

    # -------------------------------------------------
    # 1. Buat environment simulasi
    # -------------------------------------------------

    MAP_WIDTH = 60
    MAP_HEIGHT = 40
    MAP_RESOLUTION = 0.1

    VEHICLE_LENGTH = 0.4
    VEHICLE_WIDTH = 0.3
    SAFETY_MARGIN = 0.05

    environment = EnvironmentMap(
        width=MAP_WIDTH,
        height=MAP_HEIGHT,
        resolution=MAP_RESOLUTION,
        origin_x=0.0,
        origin_y=0.0
    )

    # Obstacle pada occupancy grid
    environment.add_obstacle(
        22, 8, 28, 12
    )

    # -------------------------------------------------
    # 2. Buat CollisionChecker
    # -------------------------------------------------

    collision_checker = CollisionChecker(
        environment=environment,
        vehicle_length=VEHICLE_LENGTH,
        vehicle_width=VEHICLE_WIDTH,
        safety_margin=SAFETY_MARGIN
    )

    # -------------------------------------------------
    # 3. Inisialisasi Hybrid A*
    # -------------------------------------------------

    planner = HybridAStar(
        collision_checker=collision_checker,
        collision_check_step=MAP_RESOLUTION / 2.0,
        max_iterations=10000
    )

    # -------------------------------------------------
    # 4. Tentukan start dan goal
    # -------------------------------------------------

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

    # -------------------------------------------------
    # 5. Jalankan pencarian
    # -------------------------------------------------

    print("\nRunning Hybrid A*...")

    path = planner.search(start, goal)

    if path is None:

        print("[FAIL] Path not found.")

    else:

        print("[PASS] Path found.")
        print(f"Path nodes          : {len(path)}")
        print(f"Path cost           : {planner.path_cost:.3f}")
        print(f"Search iterations   : {planner.iterations}")
        print(
            f"Collision rejections: "
            f"{planner.collision_rejections}"
        )

        # -------------------------------------------------
        # 6. Visualisasi
        # -------------------------------------------------

        visualize_hybrid_astar(
            environment=environment,
            path=path,
            start=start,
            goal=goal,
            vehicle_length=VEHICLE_LENGTH,
            vehicle_width=VEHICLE_WIDTH,
            safety_margin=SAFETY_MARGIN,
            max_footprints=7,
            show=True
        )
