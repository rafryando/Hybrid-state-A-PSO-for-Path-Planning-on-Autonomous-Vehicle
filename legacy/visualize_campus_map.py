
import numpy as np
import matplotlib.pyplot as plt

from pathlib import Path

from environment.campus_data import CampusData


HERE = Path(__file__).resolve().parent

MAP_PATH = HERE / "campus_map.pgm"
NODES_PATH = HERE / "campus_nodes.json"


def get_display_grid(environment):
    """
    Mengubah occupancy grid menjadi matriks visualisasi.

    Free cell     : 1.0 (putih)
    Occupied cell : 0.0 (hitam)
    Unknown cell  : 0.5 (abu-abu)
    """

    grid = environment.get_grid()

    display_grid = np.full(
        grid.shape,
        0.5,
        dtype=np.float32
    )

    display_grid[grid == 0] = 1.0
    display_grid[grid == 1] = 0.0

    return display_grid


def visualize_campus_map(
    campus,
    show_labels=True,
    highlight_ids=(0, 36),
    show=True
):
    """
    Visualisasi occupancy grid dan checkpoint kampus.

    Koordinat checkpoint menggunakan sistem koordinat dunia (meter).
    """

    environment = campus.environment

    width = environment.width
    height = environment.height

    resolution = environment.resolution
    origin_x = environment.origin_x
    origin_y = environment.origin_y

    display_grid = get_display_grid(environment)

    # Batas peta dalam koordinat dunia
    extent = (
        float(origin_x),
        float(origin_x + width * resolution),
        float(origin_y),
        float(origin_y + height * resolution)
    )

    fig, ax = plt.subplots(figsize=(14, 10))

    # -------------------------------------------------
    # 1. Occupancy grid
    # -------------------------------------------------

    ax.imshow(
        display_grid,
        cmap="gray",
        origin="lower",
        extent=extent,
        interpolation="nearest",
        vmin=0.0,
        vmax=1.0
    )

    # -------------------------------------------------
    # 2. Seluruh checkpoint
    # -------------------------------------------------

    checkpoint_ids = []
    checkpoint_x = []
    checkpoint_y = []

    for checkpoint_id, checkpoint in campus.checkpoints.items():

        checkpoint_ids.append(checkpoint_id)
        checkpoint_x.append(checkpoint.x)
        checkpoint_y.append(checkpoint.y)

    ax.scatter(
        checkpoint_x,
        checkpoint_y,
        s=35,
        c="deepskyblue",
        edgecolors="black",
        linewidths=0.5,
        label="Campus Checkpoints",
        zorder=3
    )

    # -------------------------------------------------
    # 3. Label checkpoint
    # -------------------------------------------------

    if show_labels:

        for checkpoint_id, checkpoint in campus.checkpoints.items():

            ax.annotate(
                str(checkpoint_id),
                (checkpoint.x, checkpoint.y),
                xytext=(3, 3),
                textcoords="offset points",
                fontsize=6,
                color="blue",
                zorder=4
            )

    # -------------------------------------------------
    # 4. Highlight checkpoint tertentu
    # -------------------------------------------------

    highlight_colors = {
        0: "lime",
        36: "red"
    }

    for checkpoint_id in highlight_ids:

        if checkpoint_id not in campus.checkpoints:
            continue

        checkpoint = campus.get_checkpoint(checkpoint_id)

        color = highlight_colors.get(
            checkpoint_id,
            "yellow"
        )

        ax.scatter(
            checkpoint.x,
            checkpoint.y,
            s=120,
            c=color,
            edgecolors="black",
            linewidths=1.0,
            label=f"Checkpoint {checkpoint_id}",
            zorder=5
        )

        ax.annotate(
            f"ID {checkpoint_id}: {checkpoint.description}",
            (checkpoint.x, checkpoint.y),
            xytext=(8, 8),
            textcoords="offset points",
            fontsize=8,
            color="black",
            bbox={
                "boxstyle": "round,pad=0.3",
                "facecolor": "white",
                "alpha": 0.8
            },
            zorder=6
        )

    # -------------------------------------------------
    # 5. Informasi peta
    # -------------------------------------------------

    info = (
        f"Map size: {width} x {height} cells\n"
        f"Resolution: {resolution:.2f} m/cell\n"
        f"Checkpoints: {len(campus.checkpoints)}\n"
        f"Origin X: {origin_x:.3f} m\n"
        f"Origin Y: {origin_y:.3f} m"
    )

    ax.text(
        0.02,
        0.98,
        info,
        transform=ax.transAxes,
        verticalalignment="top",
        fontsize=9,
        bbox={
            "boxstyle": "round",
            "facecolor": "white",
            "alpha": 0.9
        },
        zorder=7
    )

    # -------------------------------------------------
    # 6. Pengaturan tampilan
    # -------------------------------------------------

    ax.set_title(
        "Campus Occupancy Grid and Checkpoints",
        fontsize=14
    )

    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")

    ax.set_aspect("equal", adjustable="box")
    ax.legend(loc="upper right")

    ax.grid(
        True,
        linestyle="--",
        alpha=0.2
    )

    fig.tight_layout()

    if show:
        plt.show()

    return fig, ax


if __name__ == "__main__":

    print("=" * 60)
    print("       CAMPUS MAP VISUALIZATION")
    print("=" * 60)

    campus = CampusData.load(
        map_path=MAP_PATH,
        nodes_path=NODES_PATH
    )

    print("[PASS] Campus data loaded")

    print(f"Map dimensions: "
          f"{campus.environment.width} x "
          f"{campus.environment.height}")

    print(f"Checkpoints: {len(campus.checkpoints)}")

    fig, ax = visualize_campus_map(
        campus,
        show_labels=True,
        highlight_ids=(0, 36),
        show=True
    )
