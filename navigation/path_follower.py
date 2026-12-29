
import math

from robotics.controller import DifferentialDriveController
from robotics.odometry import Odometry


class PathFollower:
    """Follow an ordered list of 2D waypoints using differential drive."""

    def __init__(
        self,
        controller: DifferentialDriveController,
        odometry: Odometry,
        position_tolerance: float = 0.15,
        linear_speed: float = 0.35,
        angular_gain: float = 2.0,
        max_angular_speed: float = 1.5,
        heading_tolerance: float = 0.12,
    ):
        if position_tolerance <= 0:
            raise ValueError("Position tolerance must be positive.")

        if linear_speed <= 0:
            raise ValueError("Linear speed must be positive.")

        if angular_gain <= 0 or max_angular_speed <= 0:
            raise ValueError("Angular control parameters must be positive.")

        if heading_tolerance <= 0:
            raise ValueError("Heading tolerance must be positive.")

        self.controller = controller
        self.odometry = odometry

        self.position_tolerance = position_tolerance
        self.linear_speed = linear_speed
        self.angular_gain = angular_gain
        self.max_angular_speed = max_angular_speed
        self.heading_tolerance = heading_tolerance

        self.path: list[tuple[float, float]] = []
        self.current_waypoint = 0
        self.finished = False
        self.is_turning = False

    def set_path(self, path: list[tuple[float, float]]) -> None:
        """Assign a path and reset waypoint tracking."""

        if not path:
            raise ValueError("Path cannot be empty.")

        self.path = list(path)
        self.current_waypoint = 0
        self.finished = False
        self.is_turning = False

    @staticmethod
    def normalize_angle(angle: float) -> float:
        """Normalize an angle to the range [-pi, pi]."""

        return (angle + math.pi) % (2 * math.pi) - math.pi

    def update(self) -> bool:
        """Execute one path-following control update.

        Returns True when the destination has been reached.
        """

        if self.finished:
            self.is_turning = False
            self.controller.stop()
            return True

        if not self.path:
            raise RuntimeError("No path has been assigned.")

        x, y, yaw = self.odometry.get_estimated_pose()

        target_x, target_y = self.path[self.current_waypoint]

        dx = target_x - x
        dy = target_y - y

        distance = math.hypot(dx, dy)

        # Advance to the next waypoint when close enough.
        if distance <= self.position_tolerance:
            self.current_waypoint += 1

            if self.current_waypoint >= len(self.path):
                self.finished = True
                self.is_turning = False
                self.controller.stop()
                return True

            target_x, target_y = self.path[self.current_waypoint]

            dx = target_x - x
            dy = target_y - y

            distance = math.hypot(dx, dy)

        target_heading = math.atan2(dy, dx)

        heading_error = self.normalize_angle(
            target_heading - yaw
        )

        # Rotate first when the target is outside the current heading.
        if abs(heading_error) > self.heading_tolerance:
            self.is_turning = True

            angular_velocity = max(
                -self.max_angular_speed,
                min(
                    self.max_angular_speed,
                    self.angular_gain * heading_error,
                ),
            )

            self.controller.set_velocity(
                linear_velocity=0.0,
                angular_velocity=angular_velocity,
            )

        else:
            self.is_turning = False

            # Reduce forward speed near the waypoint.
            linear_velocity = min(
                self.linear_speed,
                distance,
            )

            angular_velocity = max(
                -self.max_angular_speed,
                min(
                    self.max_angular_speed,
                    self.angular_gain * heading_error,
                ),
            )

            self.controller.set_velocity(
                linear_velocity=linear_velocity,
                angular_velocity=angular_velocity,
            )

        return False
