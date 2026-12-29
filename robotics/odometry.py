
import math
import pybullet as p


class Odometry:
    """Track ground-truth pose and estimate motion from wheel encoders."""

    def __init__(
        self,
        robot_id: int,
        left_wheel_joint: int = 0,
        right_wheel_joint: int = 1,
        wheel_radius: float = 0.10,
        wheel_base: float = 0.40,
    ):
        self.robot_id = robot_id
        self.left_wheel_joint = left_wheel_joint
        self.right_wheel_joint = right_wheel_joint

        self.wheel_radius = wheel_radius
        self.wheel_base = wheel_base

        # Initialize the estimated pose at the robot's starting pose.
        x, y, yaw = self.get_pose()

        self.estimated_x = x
        self.estimated_y = y
        self.estimated_yaw = yaw

        # Store initial wheel encoder readings.
        self.previous_left_angle = p.getJointState(
            robot_id, left_wheel_joint
        )[0]

        self.previous_right_angle = p.getJointState(
            robot_id, right_wheel_joint
        )[0]

    def get_pose(self) -> tuple[float, float, float]:
        """Return the actual robot pose from PyBullet."""

        position, orientation = p.getBasePositionAndOrientation(
            self.robot_id
        )

        _, _, yaw = p.getEulerFromQuaternion(orientation)

        return position[0], position[1], yaw

    def update(self) -> tuple[float, float, float]:
        """Estimate robot pose using wheel encoder displacement."""

        left_angle = p.getJointState(
            self.robot_id, self.left_wheel_joint
        )[0]

        right_angle = p.getJointState(
            self.robot_id, self.right_wheel_joint
        )[0]

        delta_left = left_angle - self.previous_left_angle
        delta_right = right_angle - self.previous_right_angle

        self.previous_left_angle = left_angle
        self.previous_right_angle = right_angle

        # Convert wheel rotation into linear displacement.
        distance_left = delta_left * self.wheel_radius
        distance_right = delta_right * self.wheel_radius

        # Differential-drive motion model.
        distance_center = (distance_left + distance_right) / 2.0

        delta_yaw = (
            distance_right - distance_left
        ) / self.wheel_base

        # Integrate using the midpoint heading.
        midpoint_yaw = self.estimated_yaw + delta_yaw / 2.0

        self.estimated_x += distance_center * math.cos(midpoint_yaw)
        self.estimated_y += distance_center * math.sin(midpoint_yaw)
        self.estimated_yaw += delta_yaw

        return (
            self.estimated_x,
            self.estimated_y,
            self.estimated_yaw,
        )

    def get_estimated_pose(self) -> tuple[float, float, float]:
        """Return the pose estimated from wheel encoders."""

        return (
            self.estimated_x,
            self.estimated_y,
            self.estimated_yaw,
        )

    def get_distance_from_origin(self) -> float:
        """Calculate planar distance using ground-truth pose."""

        x, y, _ = self.get_pose()

        return math.sqrt(x**2 + y**2)
