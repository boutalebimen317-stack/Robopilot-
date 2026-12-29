
import pybullet as p


def create_robot() -> int:
    """Load and configure the differential-drive robot."""

    robot_id = p.loadURDF(
        "robotics/diff_drive.urdf",
        basePosition=[0, 0, 0.15],
        useFixedBase=False,
    )

    # Configure chassis contact properties.
    p.changeDynamics(
        robot_id,
        -1,
        lateralFriction=0.5,
        spinningFriction=0.02,
        rollingFriction=0.01,
    )

    # Configure wheel-ground traction.
    for joint_index in range(p.getNumJoints(robot_id)):
        joint_info = p.getJointInfo(robot_id, joint_index)
        joint_name = joint_info[1].decode("utf-8")

        print(f"Joint {joint_index}: {joint_name}")

        p.changeDynamics(
            robot_id,
            joint_index,
            lateralFriction=1.5,
            spinningFriction=0.02,
            rollingFriction=0.001,
        )

    print("Robot loaded and wheel traction configured.")

    return robot_id
