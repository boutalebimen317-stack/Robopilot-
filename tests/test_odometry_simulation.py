import time
import math

import pybullet as p

from simulation.world import create_world
from robotics.robot import create_robot
from robotics.controller import DifferentialDriveController
from robotics.odometry import Odometry


def run_test() -> None:
    """Test encoder odometry during in-place rotation."""

    client_id = create_world()
    robot_id = create_robot()

    controller = DifferentialDriveController(robot_id)
    odometry = Odometry(robot_id)

    print("\n===== Rotational Odometry Test =====")

    try:
        controller.set_velocity(0.0, 0.5)

        for _ in range(240 * 5):
            p.stepSimulation(physicsClientId=client_id)
            odometry.update()
            time.sleep(1.0 / 240.0)

        controller.stop()

        _, _, actual_yaw = odometry.get_pose()
        _, _, estimated_yaw = odometry.get_estimated_pose()

        heading_error = abs(actual_yaw - estimated_yaw)
        heading_error = (heading_error + math.pi) % (2 * math.pi) - math.pi
        heading_error = abs(heading_error)

        print(f"Actual heading:    {actual_yaw:.3f} rad")
        print(f"Estimated heading: {estimated_yaw:.3f} rad")
        print(f"Heading error:     {heading_error:.3f} rad")

    finally:
        controller.stop()
        if p.isConnected(client_id):
            p.disconnect(physicsClientId=client_id)


if __name__ == "__main__":
    run_test()