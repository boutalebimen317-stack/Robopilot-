import pybullet as p
import math


class DistanceSensor:
    """Simulated directional distance sensor with self-hit filtering."""

    def __init__(
        self,
        robot_id: int,
        max_range: float = 3.0,
    ):
        self.robot_id = robot_id
        self.max_range = max_range

    def read_direction(self, angle_offset: float) -> float:
        """Measure distance while ignoring the robot's own body."""

        position, orientation = p.getBasePositionAndOrientation(
            self.robot_id
        )

        _, _, yaw = p.getEulerFromQuaternion(orientation)

        angle = yaw + angle_offset

        direction_x = math.cos(angle)
        direction_y = math.sin(angle)

        # Start the ray just outside the robot chassis.
        start = [
            position[0] + direction_x * 0.30,
            position[1] + direction_y * 0.30,
            position[2],
        ]

        end = [
            start[0] + direction_x * self.max_range,
            start[1] + direction_y * self.max_range,
            start[2],
        ]

        result = p.rayTest(start, end)[0]

        if result[0] == -1 or result[0] == self.robot_id:
            return self.max_range

        return result[2] * self.max_range

    def read_front(self) -> float:
        return self.read_direction(0.0)

    def read_left(self) -> float:
        return self.read_direction(math.pi / 2)

    def read_right(self) -> float:
        return self.read_direction(-math.pi / 2)