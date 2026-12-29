
import heapq
import math
from typing import Optional


GridCell = tuple[int, int]
WorldPoint = tuple[float, float]


class AStarPlanner:
    """Plan collision-free paths on a 2D occupancy grid using A*."""

    DIRECTIONS = (
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2)),
        (-1, 1, math.sqrt(2)),
        (1, -1, math.sqrt(2)),
        (1, 1, math.sqrt(2)),
    )

    def __init__(
        self,
        grid_width: int,
        grid_height: int,
        resolution: float = 0.10,
        origin: WorldPoint = (-2.0, -2.0),
    ):
        if grid_width <= 0 or grid_height <= 0:
            raise ValueError("Grid dimensions must be positive.")

        if resolution <= 0:
            raise ValueError("Grid resolution must be positive.")

        self.grid_width = grid_width
        self.grid_height = grid_height
        self.resolution = resolution
        self.origin = origin

        self.obstacles: set[GridCell] = set()

    def world_to_grid(self, point: WorldPoint) -> GridCell:
        """Convert world coordinates into grid indices."""

        x, y = point

        return (
            math.floor((x - self.origin[0]) / self.resolution),
            math.floor((y - self.origin[1]) / self.resolution),
        )

    def grid_to_world(self, cell: GridCell) -> WorldPoint:
        """Return the center of a grid cell in world coordinates."""

        x, y = cell

        return (
            self.origin[0] + (x + 0.5) * self.resolution,
            self.origin[1] + (y + 0.5) * self.resolution,
        )

    def is_valid(self, cell: GridCell) -> bool:
        """Check grid boundaries and obstacle occupancy."""

        x, y = cell

        return (
            0 <= x < self.grid_width
            and 0 <= y < self.grid_height
            and cell not in self.obstacles
        )

    def add_obstacle(
        self,
        center: WorldPoint,
        half_extents: WorldPoint,
        clearance: float = 0.35,
    ) -> None:
        """Add an axis-aligned rectangular obstacle with clearance."""

        if half_extents[0] < 0 or half_extents[1] < 0:
            raise ValueError("Obstacle half-extents cannot be negative.")

        if clearance < 0:
            raise ValueError("Clearance cannot be negative.")

        center_x, center_y = self.world_to_grid(center)

        radius_x = math.ceil(
            (half_extents[0] + clearance) / self.resolution
        )

        radius_y = math.ceil(
            (half_extents[1] + clearance) / self.resolution
        )

        for x in range(
            center_x - radius_x,
            center_x + radius_x + 1,
        ):
            for y in range(
                center_y - radius_y,
                center_y + radius_y + 1,
            ):
                if 0 <= x < self.grid_width and 0 <= y < self.grid_height:
                    self.obstacles.add((x, y))

    @staticmethod
    def heuristic(start: GridCell, goal: GridCell) -> float:
        """Calculate the octile-distance heuristic."""

        dx = abs(start[0] - goal[0])
        dy = abs(start[1] - goal[1])

        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

    def reconstruct_path(
        self,
        came_from: dict[GridCell, GridCell],
        current: GridCell,
    ) -> list[GridCell]:
        """Reconstruct the path from goal back to start."""

        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()

        return path

    def plan(
        self,
        start: WorldPoint,
        goal: WorldPoint,
    ) -> Optional[list[WorldPoint]]:
        """Find the shortest valid path using the A* algorithm."""

        start_cell = self.world_to_grid(start)
        goal_cell = self.world_to_grid(goal)

        if not self.is_valid(start_cell):
            raise ValueError("Start position is outside the grid or blocked.")

        if not self.is_valid(goal_cell):
            raise ValueError("Goal position is outside the grid or blocked.")

        open_set = [(0.0, start_cell)]

        came_from: dict[GridCell, GridCell] = {}

        g_score = {start_cell: 0.0}

        closed_set: set[GridCell] = set()

        while open_set:
            _, current = heapq.heappop(open_set)

            if current in closed_set:
                continue

            if current == goal_cell:
                grid_path = self.reconstruct_path(came_from, current)

                return [
                    self.grid_to_world(cell)
                    for cell in grid_path
                ]

            closed_set.add(current)

            for dx, dy, movement_cost in self.DIRECTIONS:
                neighbor = (current[0] + dx, current[1] + dy)

                if not self.is_valid(neighbor):
                    continue

                # Prevent diagonal movement through blocked corners.
                if dx != 0 and dy != 0:
                    horizontal = (current[0] + dx, current[1])
                    vertical = (current[0], current[1] + dy)

                    if (
                        not self.is_valid(horizontal)
                        or not self.is_valid(vertical)
                    ):
                        continue

                if neighbor in closed_set:
                    continue

                tentative_g = (
                    g_score[current] + movement_cost
                )

                if tentative_g < g_score.get(neighbor, math.inf):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    f_score = (
                        tentative_g
                        + self.heuristic(neighbor, goal_cell)
                    )

                    heapq.heappush(
                        open_set,
                        (f_score, neighbor),
                    )

        return None
