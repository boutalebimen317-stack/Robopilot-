
import math

import pybullet as p
import pybullet_data
import pytest

from robotics.robot import create_robot
from robotics.controller import DifferentialDriveController
from robotics.odometry import Odometry


@pytest.fixture
def robot_simulation():
    """Create a headless PyBullet simulation for testing."""

    client_id = p.connect(p.DIRECT)

    if client_id < 0:
        raise RuntimeError("Failed to connect to PyBullet.")

    try:
        p.setGravity(
            0,
            0,
            -9.81,
            physicsClientId=client_id,
        )

        p.setTimeStep(
            1.0 / 240.0,
            physicsClientId=client_id,
        )

        p.setAdditionalSearchPath(
            pybullet_data.getDataPath(),
            physicsClientId=client_id,
        )

        p.loadURDF(
            "plane.urdf",
            physicsClientId=client_id,
        )

        robot_id = create_robot()

        controller = DifferentialDriveController(robot_id)
        odometry = Odometry(robot_id)

        yield controller, odometry, client_id

    finally:
        p.disconnect(physicsClientId=client_id)


def run_motion(
    controller,
    odometry,
    client_id,
    linear_velocity,
    angular_velocity,
):
    """Execute a velocity command for five simulated seconds."""

    controller.set_velocity(
        linear_velocity,
        angular_velocity,
    )

    for _ in range(240 * 5):
        p.stepSimulation(physicsClientId=client_id)
        odometry.update()

    controller.stop()


def calculate_errors(odometry):
    """Compare estimated pose with PyBullet ground truth."""

    actual_x, actual_y, actual_yaw = odometry.get_pose()

    estimated_x, estimated_y, estimated_yaw = (
        odometry.get_estimated_pose()
    )

    position_error = math.hypot(
        actual_x - estimated_x,
        actual_y - estimated_y,
    )

    heading_error = abs(
        (actual_yaw - estimated_yaw + math.pi)
        % (2 * math.pi)
        - math.pi
    )

    return position_error, heading_error


def test_straight_line_odometry(robot_simulation):
    """Verify odometry during forward movement."""

    controller, odometry, client_id = robot_simulation

    run_motion(
        controller,
        odometry,
        client_id,
        linear_velocity=0.3,
        angular_velocity=0.0,
    )

    position_error, heading_error = calculate_errors(odometry)

    assert position_error < 0.15
    assert heading_error < 0.10


def test_rotational_odometry(robot_simulation):
    """Verify odometry during in-place rotation."""

    controller, odometry, client_id = robot_simulation

    run_motion(
        controller,
        odometry,
        client_id,
        linear_velocity=0.0,
        angular_velocity=0.5,
    )

    position_error, heading_error = calculate_errors(odometry)

    assert position_error < 0.15
    assert heading_error < 0.10


def test_curved_motion_odometry(robot_simulation):
    """Verify odometry during simultaneous translation and rotation."""

    controller, odometry, client_id = robot_simulation

    run_motion(
        controller,
        odometry,
        client_id,
        linear_velocity=0.3,
        angular_velocity=0.3,
    )

    position_error, heading_error = calculate_errors(odometry)

    assert position_error < 0.15
    assert heading_error < 0.10
