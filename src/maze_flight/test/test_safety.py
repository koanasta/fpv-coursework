import math
from types import SimpleNamespace

from maze_flight import safety


def make_scan(ranges, angle_min=-math.pi, increment=None):
    if increment is None:
        increment = 2 * math.pi / len(ranges)
    return SimpleNamespace(ranges=ranges, angle_min=angle_min, angle_increment=increment,
                           range_min=0.1, range_max=10.0)


def test_valid_ranges():
    values = safety.valid_ranges([0.05, 1.0, float("inf"), float("nan"), 12.0, 3.0], 0.1, 10.0)
    assert values == [1.0, 3.0]


def test_min_distance():
    assert safety.min_distance([2.0, 0.5, 3.0], 0.1, 10.0) == 0.5
    assert safety.min_distance([float("inf")], 0.1, 10.0) is None


def test_sector():
    ranges = [5.0] * 360
    ranges[180] = 0.4
    ranges[0] = 0.2
    d = safety.min_distance_in_sector(ranges, -math.pi, math.radians(1), 0.1, 10.0, 0.0,
                                      math.radians(30))
    assert d == 0.4


def test_obstacle_ahead_in_motion_direction():
    ranges = [5.0] * 360
    ranges[180] = 0.4
    scan = make_scan(ranges)
    assert safety.obstacle_ahead(scan, (0.5, 0.0), 0.0, 0.6)
    assert not safety.obstacle_ahead(scan, (-0.5, 0.0), 0.0, 0.6)
    assert not safety.obstacle_ahead(scan, (0.5, 0.0), 0.0, 0.3)


def test_obstacle_ahead_uses_yaw():
    ranges = [5.0] * 360
    ranges[270] = 0.4
    scan = make_scan(ranges)
    assert safety.obstacle_ahead(scan, (0.0, 0.5), 0.0, 0.6)
    assert not safety.obstacle_ahead(scan, (0.0, 0.5), math.pi / 2, 0.6)


def test_no_obstacle_when_hovering():
    scan = make_scan([0.2] * 360)
    assert not safety.obstacle_ahead(scan, (0.0, 0.0), 0.0, 0.6)


def test_is_stale():
    assert safety.is_stale(None, 10.0, 3.0)
    assert safety.is_stale(5.0, 10.0, 3.0)
    assert not safety.is_stale(8.0, 10.0, 3.0)


def test_yaw_from_quaternion():
    q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4))
    assert abs(safety.yaw_from_quaternion(q) - math.pi / 2) < 1e-9
    q0 = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    assert safety.yaw_from_quaternion(q0) == 0.0
