import pytest

from maze_flight.route import Mission, build_route, is_reached, point_error, to_absolute


def test_build_route():
    route = build_route([1, 2, 3, 4], [0, 0, 1, 1])
    assert route == [(1.0, 0.0), (2.0, 0.0), (3.0, 1.0), (4.0, 1.0)]


def test_route_needs_four_points():
    with pytest.raises(ValueError):
        build_route([1, 2, 3], [0, 0, 0])


def test_route_lengths_must_match():
    with pytest.raises(ValueError):
        build_route([1, 2, 3, 4], [0, 0, 0])


def test_to_absolute_positive_direction():
    targets = to_absolute((1.0, 2.0), [(5.8, 1.4), (4.0, 0.0)], 1.0)
    assert targets[0] == pytest.approx((6.8, 3.4))
    assert targets[1] == pytest.approx((5.0, 2.0))


def test_to_absolute_negative_direction():
    targets = to_absolute((0.0, 0.0), [(5.8, 1.4)], -1.0)
    assert targets[0] == pytest.approx((-5.8, -1.4))


def test_point_error():
    assert point_error((3.0, 4.0), (0.0, 0.0)) == 5.0
    assert point_error((1.0, 1.0), (1.0, 1.0)) == 0.0


def test_is_reached_boundary():
    assert is_reached((0.2, 0.0), (0.0, 0.0), 0.2)
    assert not is_reached((0.21, 0.0), (0.0, 0.0), 0.2)


def test_mission_switches_points():
    mission = Mission([(1, 0), (2, 0)])
    assert mission.current_target == (1, 0)
    error = mission.mark_reached((1.1, 0.0))
    assert error == pytest.approx(0.1)
    assert mission.current_target == (2, 0)
    mission.mark_reached((2.0, 0.05))
    assert mission.finished
    assert mission.current_target is None
    assert mission.errors == pytest.approx([0.1, 0.05])
