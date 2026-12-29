from dataclasses import dataclass, field
from typing import List, Tuple


@dataclass
class Telemetry:
    """Collect robot trajectory and navigation data during a mission."""

    actual_trajectory: List[Tuple[float, float]] = field(
        default_factory=list
    )

    estimated_trajectory: List[Tuple[float, float]] = field(
        default_factory=list
    )

    position_errors: List[float] = field(default_factory=list)

    timestamps: List[float] = field(default_factory=list)

    def record(
        self,
        timestamp: float,
        actual_pose: Tuple[float, float, float],
        estimated_pose: Tuple[float, float, float],
    ) -> None:
        """Record actual and estimated robot positions."""

        actual_x, actual_y, _ = actual_pose
        estimated_x, estimated_y, _ = estimated_pose

        self.timestamps.append(timestamp)

        self.actual_trajectory.append((actual_x, actual_y))

        self.estimated_trajectory.append(
            (estimated_x, estimated_y)
        )

        error = (
            (actual_x - estimated_x) ** 2
            + (actual_y - estimated_y) ** 2
        ) ** 0.5

        self.position_errors.append(error)

    def sample_count(self) -> int:
        """Return the number of recorded telemetry samples."""

        return len(self.timestamps)