
import matplotlib.pyplot as plt
from pathlib import Path


def plot_trajectory(path, telemetry, obstacle_center=(3.0, 0.0),
                   obstacle_size=(0.5, 0.5), start=(0.0, 0.0),
                   goal=(5.0, 0.0)):
    """Plot and save the planned path and robot trajectories."""

    planned_x = [point[0] for point in path]
    planned_y = [point[1] for point in path]

    actual_x = [point[0] for point in telemetry.actual_trajectory]
    actual_y = [point[1] for point in telemetry.actual_trajectory]

    estimated_x = [
        point[0] for point in telemetry.estimated_trajectory
    ]
    estimated_y = [
        point[1] for point in telemetry.estimated_trajectory
    ]

    figure, axes = plt.subplots(2, 1, figsize=(10, 10))

    # Display planned and measured trajectories.
    axes[0].plot(
        planned_x, planned_y,
        "b--", label="Planned A* Path"
    )

    axes[0].plot(
        actual_x, actual_y,
        "g-", label="Actual Trajectory"
    )

    axes[0].plot(
        estimated_x, estimated_y,
        "orange", linestyle="-",
        label="Estimated Trajectory"
    )

    # Display the obstacle.
    obstacle = plt.Rectangle(
        (
            obstacle_center[0] - obstacle_size[0] / 2,
            obstacle_center[1] - obstacle_size[1] / 2,
        ),
        obstacle_size[0],
        obstacle_size[1],
        color="red",
        alpha=0.5,
        label="Obstacle",
    )

    axes[0].add_patch(obstacle)

    axes[0].scatter(
        start[0], start[1],
        color="black", marker="o", label="Start"
    )

    axes[0].scatter(
        goal[0], goal[1],
        color="purple", marker="x", label="Goal"
    )

    axes[0].set_title("RoboPilot - Autonomous Navigation")
    axes[0].set_xlabel("X Position (m)")
    axes[0].set_ylabel("Y Position (m)")
    axes[0].legend()
    axes[0].grid(True)
    axes[0].axis("equal")

    # Display position estimation error.
    axes[1].plot(
        telemetry.timestamps,
        telemetry.position_errors,
        color="red",
        label="Position Error",
    )

    axes[1].set_title("Odometry Estimation Error")
    axes[1].set_xlabel("Mission Time (s)")
    axes[1].set_ylabel("Error (m)")
    axes[1].legend()
    axes[1].grid(True)

    figure.tight_layout()

    # Save the visualization.
    results_folder = Path(__file__).resolve().parent.parent / "results"
    results_folder.mkdir(exist_ok=True)

    image_path = results_folder / "trajectory_plot.png"
    figure.savefig(image_path, dpi=300, bbox_inches="tight")

    print(f"Trajectory plot saved to: {image_path}")

    plt.show()
