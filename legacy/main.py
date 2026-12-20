
import matplotlib.pyplot as plt

import config
from environment.map import EnvironmentMap


def main():

    env = EnvironmentMap(
        config.MAP_WIDTH,
        config.MAP_HEIGHT,
        config.GRID_RESOLUTION
    )

    # Contoh rintangan sementara
    env.add_obstacle(30, 20, 40, 60)
    env.add_obstacle(55, 55, 75, 65)

    grid = env.get_grid()

    plt.figure(figsize=(8, 8))

    plt.imshow(
        grid,
        cmap="binary",
        origin="lower",
        extent=[
            0,
            config.MAP_WIDTH,
            0,
            config.MAP_HEIGHT
        ]
    )

    # Start and goal
    plt.scatter(
        config.START[0],
        config.START[1],
        color="green",
        label="Start"
    )

    plt.scatter(
        config.GOAL[0],
        config.GOAL[1],
        color="red",
        label="Goal"
    )

    plt.title("AV Trajectory Planning - Environment")
    plt.xlabel("X (grid cell)")
    plt.ylabel("Y (grid cell)")
    plt.legend()
    plt.grid(alpha=0.2)
    plt.show()


if __name__ == "__main__":
    main()
