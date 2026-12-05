import math

import pytest

from maze_flight import follower


def test_distance_to_segment():
    assert follower.distance_to_segment((1, 1), (0, 0), (2, 0)) == 1.0
    assert follower.distance_to_segment((3, 0), (0, 0), (2, 0)) == 1.0
    assert follower.distance_to_segment((1, 1), (0, 0), (0, 0)) == pytest.approx(math.sqrt(2))


def test_closest_segment():
    points = [(0, 0), (2, 0), (2, 2), (0, 2)]
    assert follower.closest_segment((1, 0.1), points) == 0
    assert follower.closest_segment((2.1, 1), points) == 1
    assert follower.closest_segment((1, 2.2), points) == 2


def test_lookahead_point():
    points = [(0, 0), (0.3, 0), (2, 0), (2, 2)]
    assert follower.lookahead_point((0, 0), points, 0.5) == (2, 0)
    assert follower.lookahead_point((1.9, 0), points, 0.5) == (2, 2)
    assert follower.lookahead_point((5, 5), [(1, 1)], 0.5) == (1, 1)


def test_speed_limits():
    assert follower.speed_for_distance(10.0, 0.7, 0.1, 1.0) == 0.7
    assert follower.speed_for_distance(0.5, 0.7, 0.1, 1.0) == pytest.approx(0.35)
    assert follower.speed_for_distance(0.01, 0.7, 0.1, 1.0) == 0.1
    assert follower.speed_for_distance(0.5, 0.7, 0.1, 0.0) == 0.7


def test_velocity_never_exceeds_limit():
    points = [(0, 0), (10, 0)]
    vx, vy = follower.velocity_command((0, 0), points, (10, 0), 0.7, 0.1, 1.0, 0.6)
    assert math.hypot(vx, vy) <= 0.7 + 1e-9
    assert vx > 0 and abs(vy) < 1e-9


def test_velocity_slows_near_goal():
    points = [(0, 0), (1, 0)]
    far = follower.velocity_command((0, 0), [(0, 0), (10, 0)], (10, 0), 0.7, 0.1, 1.0, 0.6)
    near = follower.velocity_command((0.8, 0), points, (1, 0), 0.7, 0.1, 1.0, 0.6)
    assert math.hypot(*near) < math.hypot(*far)


def test_velocity_direction_to_lookahead():
    points = [(0, 0), (0, 3)]
    vx, vy = follower.velocity_command((0, 0), points, (0, 3), 0.7, 0.1, 1.0, 0.6)
    assert abs(vx) < 1e-9 and vy > 0


def test_zero_velocity_at_target():
    assert follower.velocity_command((1, 1), [(1, 1)], (1, 1), 0.7, 0.1, 1.0, 0.6) == (0.0, 0.0)
