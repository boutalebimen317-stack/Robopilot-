from dataclasses import dataclass
import time


@dataclass
class MissionMetrics:
    """Collect basic performance metrics during a robot mission."""

    obstacle_detections: int = 0
    turning_time: float = 0.0
    forward_time: float = 0.0
    start_time: float = 0.0
    end_time: float = 0.0

    def start(self) -> None:
        """Record mission start time."""
        self.start_time = time.monotonic()

    def record_obstacle(self) -> None:
        """Count a detected obstacle."""
        self.obstacle_detections += 1

    def record_forward(self, duration: float) -> None:
        """Accumulate forward movement time."""
        self.forward_time += duration

    def record_turning(self, duration: float) -> None:
        """Accumulate turning time."""
        self.turning_time += duration

    def finish(self) -> None:
        """Record mission completion time."""
        self.end_time = time.monotonic()

    @property
    def mission_duration(self) -> float:
        """Return total mission duration."""
        if self.end_time == 0.0:
            return 0.0

        return self.end_time - self.start_time

    def print_summary(self) -> None:
        """Print a readable mission performance report."""

        print("\n===== RoboPilot Mission Report =====")
        print(f"Mission duration: {self.mission_duration:.2f} s")
        print(f"Obstacle detections: {self.obstacle_detections}")
        print(f"Forward time: {self.forward_time:.2f} s")
        print(f"Turning time: {self.turning_time:.2f} s")
        print("===================================\n")