
import pytest

from navigation.path_planner import AStarPlanner


@pytest.fixture
def planner():
    """Create a grid whose world origin is (0, 0)."""
    return AStarPlanner(
        grid_width=40,
        grid_height=40,
        resolution=0.1,
        origin=(0.0, 0.0),
    )


def test_finds_straight_path(planner):
    path = planner.plan((0.05, 0.05), (1.05, 0.05))

    assert path is not None
    assert len(path) == 11


def test_finds_path_around_obstacle(planner):
    planner.add_obstacle(
        center=(1.0, 1.0),
        half_extents=(0.2, 0.2),
        clearance=0.1,
    )

    path = planner.plan((0.45, 1.05), (1.55, 1.05))

    assert path is not None

    for point in path:
        assert planner.world_to_grid(point) not in planner.obstacles


def test_returns_single_point_when_start_equals_goal(planner):
    path = planner.plan((0.55, 0.55), (0.55, 0.55))

    assert path is not None
    assert len(path) == 1


def test_rejects_blocked_goal(planner):
    planner.obstacles.add((10, 10))

    with pytest.raises(ValueError, match="Goal position"):
        planner.plan(
            (0.55, 0.55),
            planner.grid_to_world((10, 10)),
        )


def test_returns_none_when_no_path_exists():
    planner = AStarPlanner(
        10,
        10,
        resolution=0.1,
        origin=(0.0, 0.0),
    )

    for y in range(planner.grid_height):
        planner.obstacles.add((5, y))

    path = planner.plan((0.05, 0.05), (0.85, 0.05))

    assert path is None


def test_prevents_diagonal_corner_cutting():
    planner = AStarPlanner(
        5,
        5,
        resolution=0.1,
        origin=(0.0, 0.0),
    )

    planner.obstacles.add((1, 0))
    planner.obstacles.add((0, 1))

    path = planner.plan((0.05, 0.05), (0.15, 0.15))

    assert path is None


def test_world_grid_conversion():
    planner = AStarPlanner(
        20,
        20,
        resolution=0.1,
        origin=(-1.0, -1.0),
    )

    point = (0.55, 0.35)

    cell = planner.world_to_grid(point)
    reconstructed = planner.grid_to_world(cell)

    assert cell == (15, 13)
    assert reconstructed == pytest.approx((0.55, 0.35))


def test_rejects_invalid_grid_dimensions():
    with pytest.raises(ValueError):
        AStarPlanner(0, 20)


def test_rejects_invalid_resolution():
    with pytest.raises(ValueError):
        AStarPlanner(20, 20, resolution=0)

def test_plans_around_robopilot_world_obstacle():
    """Verify planning around the obstacle used in the PyBullet world."""

    planner = AStarPlanner(
        grid_width=80,
        grid_height=60,
        resolution=0.1,
        origin=(-1.0, -3.0),
    )

    # Match the obstacle in simulation/world.py.
    planner.add_obstacle(
        center=(3.0, 0.0),
        half_extents=(0.25, 0.25),
        clearance=0.35,
    )

    path = planner.plan(
        start=(0.0, 0.0),
        goal=(5.0, 0.0),
    )

    assert path is not None
    assert len(path) > 1

    # Every waypoint must be outside occupied grid cells.
    for point in path:
        assert planner.world_to_grid(point) not in planner.obstacles

    # The path must go around, rather than through, the obstacle.
    assert any(abs(y) > 0.35 for _, y in path)

