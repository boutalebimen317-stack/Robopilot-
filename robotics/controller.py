
import pybullet as p


class DifferentialDriveController:
    """Velocity controller for a two-wheel differential-drive robot."""

    def __init__(
        self,
        robot_id: int,
        wheel_radius: float = 0.10,
        wheel_base: float = 0.40,
    ):
        self.robot_id = robot_id
        self.wheel_radius = wheel_radius
        self.wheel_base = wheel_base

        self.left_wheel_joint = 0
        self.right_wheel_joint = 1

        self.max_force = 20.0

    def set_velocity(
        self,
        linear_velocity: float,
        angular_velocity: float,
    ) -> None:
        """Convert linear/angular velocity into wheel angular velocities."""

        left_velocity = (
            linear_velocity
            - angular_velocity * self.wheel_base / 2
        ) / self.wheel_radius

        right_velocity = (
            linear_velocity
            + angular_velocity * self.wheel_base / 2
        ) / self.wheel_radius

        p.setJointMotorControl2(
            self.robot_id,
            self.left_wheel_joint,
            p.VELOCITY_CONTROL,
            targetVelocity=left_velocity,
            force=self.max_force,
        )

        p.setJointMotorControl2(
            self.robot_id,
            self.right_wheel_joint,
            p.VELOCITY_CONTROL,
            targetVelocity=right_velocity,
            force=self.max_force,
        )

    def stop(self) -> None:
        self.set_velocity(0.0, 0.0)
