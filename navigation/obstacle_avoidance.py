import time
from enum import Enum, auto

from robotics.controller import DifferentialDriveController
from robotics.sensors import DistanceSensor
from mission.metrics import MissionMetrics


class NavigationState(Enum):
    FORWARD = auto()
    TURNING = auto()


class ObstacleAvoidance:
    """Reactive obstacle avoidance with mission performance tracking."""

    def __init__(
        self,
        controller: DifferentialDriveController,
        sensor: DistanceSensor,
        metrics: MissionMetrics,
        safe_distance: float = 0.8,
        turn_duration: float = 1.5,
    ):
        self.controller = controller
        self.sensor = sensor
        self.metrics = metrics

        self.safe_distance = safe_distance
        self.turn_duration = turn_duration

        self.state = NavigationState.FORWARD
        self.turn_direction = 1.0
        self.turn_start_time = 0.0
        self.last_update_time = time.monotonic()

    def update(self) -> None:
        """Update navigation, motion commands, and mission metrics."""

        now = time.monotonic()
        elapsed = now - self.last_update_time
        self.last_update_time = now

        if self.state == NavigationState.FORWARD:
            self.metrics.record_forward(elapsed)
        else:
            self.metrics.record_turning(elapsed)

        front_distance = self.sensor.read_front()

        if self.state == NavigationState.FORWARD:
            if front_distance < self.safe_distance:
                left_distance = self.sensor.read_left()
                right_distance = self.sensor.read_right()

                self.turn_direction = (
                    1.0 if left_distance >= right_distance else -1.0
                )

                self.metrics.record_obstacle()

                self.state = NavigationState.TURNING
                self.turn_start_time = now

                direction = "left" if self.turn_direction > 0 else "right"

                print(
                    f"Obstacle at {front_distance:.2f} m. "
                    f"Turning {direction}."
                )

        elif self.state == NavigationState.TURNING:
            elapsed_turn = now - self.turn_start_time

            if elapsed_turn >= self.turn_duration:
                if front_distance > self.safe_distance * 1.5:
                    self.state = NavigationState.FORWARD
                    print("Turn complete. Path clear, moving forward.")
                else:
                    self.turn_start_time = now
                    print("Obstacle still ahead. Continuing turn.")

        if self.state == NavigationState.FORWARD:
            self.controller.set_velocity(0.5, 0.0)
        else:
            self.controller.set_velocity(0.0, self.turn_direction)