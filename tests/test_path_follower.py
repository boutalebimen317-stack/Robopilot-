
import pytest

from navigation.path_follower import PathFollower


class MockController:
    """Record velocity commands without running PyBullet."""

    def __init__(self):
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.stop_called = False

    def set_velocity(self, linear_velocity, angular_velocity):
        self.linear_velocity = linear_velocity
        self.angular_velocity = angular_velocity

    def stop(self):
        self.stop_called = True
        self.set_velocity(0.0, 0.0)


class MockOdometry:
    """Provide a controllable estimated robot pose."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x = x
        self.y = y
        self.yaw = yaw

    def get_estimated_pose(self):
        return self.x, self.y, self.yaw


@pytest.fixture
def path_follower():
    controller = MockController()
    odometry = MockOdometry()

    follower = PathFollower(
        controller=controller,
        odometry=odometry,
    )

    return follower, controller, odometry


def test_rejects_empty_path(path_follower):
    follower, _, _ = path_follower

    with pytest.raises(ValueError, match="Path cannot be empty"):
        follower.set_path([])


def test_requires_path_before_update(path_follower):
    follower, _, _ = path_follower

    with pytest.raises(RuntimeError, match="No path"):
        follower.update()


def test_rotates_toward_waypoint(path_follower):
    follower, controller, _ = path_follower

    follower.set_path([(0.0, 1.0)])

    finished = follower.update()

    assert not finished
    assert controller.linear_velocity == 0.0
    assert controller.angular_velocity > 0.0


def test_moves_forward_when_aligned(path_follower):
    follower, controller, _ = path_follower

    follower.set_path([(2.0, 0.0)])

    finished = follower.update()

    assert not finished
    assert controller.linear_velocity > 0.0
    assert controller.angular_velocity == pytest.approx(0.0)


def test_advances_to_next_waypoint(path_follower):
    follower, _, odometry = path_follower

    follower.set_path([
        (0.5, 0.0),
        (0.5, 1.0),
    ])

    odometry.x = 0.5

    finished = follower.update()

    assert not finished
    assert follower.current_waypoint == 1


def test_stops_at_destination(path_follower):
    follower, controller, odometry = path_follower

    follower.set_path([(0.5, 0.0)])

    odometry.x = 0.5

    finished = follower.update()

    assert finished
    assert follower.finished
    assert controller.stop_called


def test_normalizes_angle():
    angle = PathFollower.normalize_angle(3.0 * 3.141592653589793)

    assert angle == pytest.approx(-3.141592653589793)


def test_rejects_invalid_configuration():
    controller = MockController()
    odometry = MockOdometry()

    with pytest.raises(ValueError):
        PathFollower(
            controller,
            odometry,
            position_tolerance=0,
        )
