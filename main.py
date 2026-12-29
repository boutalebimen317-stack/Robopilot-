
import time
import math
import pybullet as p

from simulation.world import create_world
from robotics.robot import create_robot
from robotics.controller import DifferentialDriveController
from robotics.odometry import Odometry
from robotics.sensors import DistanceSensor

from navigation.path_planner import AStarPlanner
from navigation.path_follower import PathFollower

from mission.metrics import MissionMetrics
from visualization.telemetry import Telemetry
from visualization.trajectory_plotter import plot_trajectory


def main() -> None:
    client_id = create_world()
    robot_id = create_robot()

    controller = DifferentialDriveController(robot_id)
    odometry = Odometry(robot_id)
    sensor = DistanceSensor(robot_id)

    metrics = MissionMetrics()
    telemetry = Telemetry()

    # Build a 2D occupancy grid matching the simulation world.
    planner = AStarPlanner(
        grid_width=80,
        grid_height=60,
        resolution=0.1,
        origin=(-1.0, -3.0),
    )

    # Add the obstacle from simulation/world.py.
    planner.add_obstacle(
        center=(3.0, 0.0),
        half_extents=(0.25, 0.25),
        clearance=0.35,
    )

    start = (0.0, 0.0)
    goal = (5.0, 0.0)

    path = planner.plan(start, goal)

    if path is None:
        print("No valid path found.")
        p.disconnect(physicsClientId=client_id)
        return

    print(f"Path planned successfully: {len(path)} waypoints.")

    follower = PathFollower(
        controller=controller,
        odometry=odometry,
        position_tolerance=0.10,
        linear_speed=0.35,
    )

    follower.set_path(path)

    metrics.start()

    print("RoboPilot autonomous path following started.")

    mission_completed = False
    previous_time = time.monotonic()

    # Allow more time for the robot to complete its route.
    max_simulation_seconds = 80

    try:
        for step in range(240 * max_simulation_seconds):
            if not p.isConnected(client_id):
                print("Simulation window closed.")
                break

            current_time = time.monotonic()
            elapsed = current_time - previous_time
            previous_time = current_time

            # Track the follower's previous control state.
            if follower.is_turning:
                metrics.record_turning(elapsed)
            else:
                metrics.record_forward(elapsed)

            # Execute one path-following update.
            mission_completed = follower.update()

            # Advance the physics simulation.
            p.stepSimulation(physicsClientId=client_id)

            # Update encoder-based odometry.
            odometry.update()

            # Record trajectories once per second.
            if step % 240 == 0:
                telemetry.record(
                    timestamp=step / 240.0,
                    actual_pose=odometry.get_pose(),
                    estimated_pose=odometry.get_estimated_pose(),
                )

            # Read distance sensors and print robot position once per second.
            if step % 240 == 0:
                front = sensor.read_front()
                left = sensor.read_left()
                right = sensor.read_right()

                print(
                    f"Front: {front:.2f} m | "
                    f"Left: {left:.2f} m | "
                    f"Right: {right:.2f} m"
                )

                x, y, _ = odometry.get_estimated_pose()

                print(
                    f"Estimated position: "
                    f"x={x:.2f} m, y={y:.2f} m"
                )

            if mission_completed:
                print("Destination reached successfully.")
                break

            time.sleep(1.0 / 240.0)

        if not mission_completed and p.isConnected(client_id):
            print("Mission ended before reaching the destination.")

    finally:
        controller.stop()
        metrics.finish()

        if p.isConnected(client_id):
            actual_x, actual_y, actual_yaw = odometry.get_pose()

            estimated_x, estimated_y, estimated_yaw = (
                odometry.get_estimated_pose()
            )

            # Calculate position estimation error.
            position_error = math.hypot(
                actual_x - estimated_x,
                actual_y - estimated_y,
            )

            # Calculate shortest angular difference.
            heading_error = abs(
                (
                    actual_yaw - estimated_yaw + math.pi
                ) % (2 * math.pi) - math.pi
            )

            print("\n===== Odometry Comparison =====")

            print(
                f"Actual pose:    "
                f"x={actual_x:.2f}, y={actual_y:.2f}, "
                f"yaw={actual_yaw:.2f} rad"
            )

            print(
                f"Estimated pose: "
                f"x={estimated_x:.2f}, y={estimated_y:.2f}, "
                f"yaw={estimated_yaw:.2f} rad"
            )

            print(f"Position error: {position_error:.3f} m")
            print(f"Heading error:  {heading_error:.3f} rad")

            print("==============================")

        print(f"Telemetry samples collected: {telemetry.sample_count()}")

        metrics.print_summary()

        # Display the planned path and recorded robot trajectories.
        if telemetry.sample_count() > 0:
            plot_trajectory(
                path=path,
                telemetry=telemetry,
                obstacle_center=(3.0, 0.0),
                obstacle_size=(0.5, 0.5),
                start=start,
                goal=goal,
            )

        if p.isConnected(client_id):
            p.disconnect(physicsClientId=client_id)


if __name__ == "__main__":
    main()
