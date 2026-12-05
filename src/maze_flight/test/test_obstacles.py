import random

import numpy as np

from maze_flight import obstacles
from maze_flight.grid_map import GridMap


def corridor():
    data = np.zeros((40, 100))
    data[0, :] = 100
    data[39, :] = 100
    return GridMap(data, 0.1, 0.0, 0.0)


def test_sdf_contains_size_and_pose():
    sdf = obstacles.obstacle_sdf("box1", 1.0, 2.0, 0.5, 4.0)
    assert "box1" in sdf
    assert "<pose>1.000 2.000 2.000 0 0 0</pose>" in sdf
    assert "0.5 0.5 4.0" in sdf


def test_points_along_path():
    pts = obstacles.points_along_path([(0, 0), (1, 0)], 0.25)
    assert pts[0] == (0, 0)
    assert pts[-1] == (1, 0)
    assert len(pts) == 5


def test_distance_to_occupied():
    grid = corridor()
    d = obstacles.distance_to_occupied(grid, 5.0, 0.55, 1.0)
    assert abs(d - 0.5) < 1e-9
    assert obstacles.distance_to_occupied(grid, 5.0, 2.0, 0.5) == float("inf")


def test_add_box_does_not_change_original():
    grid = corridor()
    with_box = obstacles.add_box(grid, 5.0, 2.0, 0.5)
    assert with_box.is_occupied(*with_box.world_to_cell(5.0, 2.0))
    assert grid.is_free(*grid.world_to_cell(5.0, 2.0))


def test_valid_place_rules():
    grid = corridor()
    drone, goal = (1.0, 2.0), (9.0, 2.0)
    assert obstacles.is_valid_place(grid, 5.0, 2.0, 0.5, drone, goal, 1.5, 1.0, 0.6)
    assert not obstacles.is_valid_place(grid, 1.5, 2.0, 0.5, drone, goal, 1.5, 1.0, 0.6)
    assert not obstacles.is_valid_place(grid, 8.5, 2.0, 0.5, drone, goal, 1.5, 1.0, 0.6)
    assert not obstacles.is_valid_place(grid, 5.0, 0.3, 0.5, drone, goal, 1.5, 1.0, 0.6)


def test_path_exists_with_box():
    grid = corridor()
    assert obstacles.path_exists_with_box(grid, 5.0, 1.0, 0.4, (1.0, 2.0), (9.0, 2.0), 0.3)
    assert not obstacles.path_exists_with_box(grid, 5.0, 2.0, 3.6, (1.0, 2.0), (9.0, 2.0), 0.3)


def test_choose_on_path():
    grid = corridor()
    rng = random.Random(1)
    place = obstacles.choose_on_path(grid, [(1.0, 2.0), (9.0, 2.0)], (1.0, 2.0), (9.0, 2.0),
                                     rng, size=0.4, safety_margin=0.3)
    assert place is not None
    assert 2.5 <= place[0] <= 8.0
    assert abs(place[1] - 2.0) < 1e-9


def test_choose_on_path_none_when_too_short():
    grid = corridor()
    place = obstacles.choose_on_path(grid, [(1.0, 2.0), (2.0, 2.0)], (1.0, 2.0), (2.0, 2.0),
                                     random.Random(0))
    assert place is None


def test_path_ahead_drops_passed_part():
    path = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
    assert obstacles.path_ahead(path, (2.0, 0.5)) == [(2.0, 0.5), (2.0, 2.0)]
    assert obstacles.path_ahead([(1.0, 1.0)], (0.0, 0.0)) == [(1.0, 1.0)]


def test_choose_never_behind_drone():
    grid = corridor()
    path = [(1.0, 2.0), (9.0, 2.0)]
    for seed in range(5):
        place = obstacles.choose_on_path(grid, path, (4.0, 2.0), (9.0, 2.0),
                                         random.Random(seed), size=0.4, safety_margin=0.3)
        assert place[0] >= 5.5


def test_path_through_unknown_does_not_count():
    data = np.full((40, 100), -1)
    data[0, :] = 100
    data[39, :] = 100
    data[1:39, 0:60] = 0
    grid = GridMap(data, 0.1, 0.0, 0.0)
    assert not obstacles.path_exists_with_box(grid, 3.0, 2.0, 0.5, (1.0, 2.0), (8.0, 2.0), 0.3)
    data[1:39, :] = 0
    grid = GridMap(data, 0.1, 0.0, 0.0)
    assert obstacles.path_exists_with_box(grid, 3.0, 2.0, 0.5, (1.0, 2.0), (8.0, 2.0), 0.3)
