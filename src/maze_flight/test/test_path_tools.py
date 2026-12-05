import math

import numpy as np
import pytest

from maze_flight.grid_map import GridMap
from maze_flight import path_tools


def empty_grid(rows=20, cols=20):
    return GridMap(np.zeros((rows, cols)), 0.1, 0.0, 0.0)


def test_path_length():
    assert path_tools.path_length([(0, 0), (3, 4), (3, 6)]) == 7.0
    assert path_tools.path_length([(1, 1)]) == 0.0
    assert path_tools.path_length([]) == 0.0


def test_count_moves():
    cells = [(0, 0), (0, 1), (1, 2), (2, 3), (2, 4)]
    assert path_tools.count_moves(cells) == (2, 2)


def test_remove_collinear():
    cells = [(0, 0), (0, 1), (0, 2), (1, 3), (2, 4), (2, 5)]
    assert path_tools.remove_collinear(cells) == [(0, 0), (0, 2), (2, 4), (2, 5)]


def test_remove_collinear_short():
    assert path_tools.remove_collinear([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_count_turns():
    assert path_tools.count_turns([(0, 0), (1, 0), (2, 0)]) == 0
    assert path_tools.count_turns([(0, 0), (1, 0), (1, 1), (2, 1)]) == 2


def test_line_is_free():
    data = np.zeros((10, 10))
    data[5, 5] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    assert path_tools.line_is_free(grid, (0, 0), (0, 9))
    assert not path_tools.line_is_free(grid, (5, 0), (5, 9))
    assert not path_tools.line_is_free(grid, (0, 0), (9, 9))


def test_smoothing_off_keeps_corners():
    cells = [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2)]
    result = path_tools.smooth_path(empty_grid(), cells, path_tools.SMOOTHING_OFF)
    assert result == [(0, 0), (0, 2), (2, 2)]


def test_smoothing_on_empty_grid_gives_straight_line():
    cells = [(0, 0), (0, 1), (0, 2), (1, 3), (2, 4), (3, 4), (4, 4)]
    result = path_tools.smooth_path(empty_grid(), cells, path_tools.SMOOTHING_FULL)
    assert result == [(0, 0), (4, 4)]


def test_smoothing_keeps_corner_near_wall():
    data = np.zeros((10, 10))
    data[0:5, 5] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    cells = [(0, 4), (1, 4), (2, 4), (3, 4), (4, 4), (5, 4), (5, 5), (5, 6),
             (4, 6), (3, 6), (2, 6), (1, 6), (0, 6)]
    result = path_tools.smooth_path(grid, cells, path_tools.SMOOTHING_FULL)
    assert result[0] == (0, 4)
    assert result[-1] == (0, 6)
    assert len(result) >= 3
    pts = path_tools.cells_to_points(grid, result)
    assert not path_tools.path_is_blocked(grid, pts)


def test_full_smoothing_not_longer_than_once():
    data = np.zeros((30, 30))
    data[5:25, 15] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    cells = [(2, 2)] + [(2, c) for c in range(3, 14)] + [(r, 14) for r in range(3, 26)] + \
        [(26, c) for c in range(14, 17)] + [(r, 17) for r in range(25, 2, -1)] + [(2, 27)]
    off = path_tools.smooth_path(grid, cells, path_tools.SMOOTHING_OFF)
    once = path_tools.smooth_path(grid, cells, path_tools.SMOOTHING_ONCE)
    full = path_tools.smooth_path(grid, cells, path_tools.SMOOTHING_FULL)
    assert len(full) <= len(once) <= len(off)
    lo = path_tools.path_length(path_tools.cells_to_points(grid, off))
    lf = path_tools.path_length(path_tools.cells_to_points(grid, full))
    assert lf <= lo + 1e-9


def test_unknown_smoothing_mode():
    with pytest.raises(ValueError):
        path_tools.smooth_path(empty_grid(), [(0, 0), (1, 1), (2, 3)], "bad")


def test_path_is_blocked():
    data = np.zeros((10, 10))
    grid = GridMap(data, 0.1, 0.0, 0.0)
    points = [(0.05, 0.05), (0.95, 0.05)]
    assert not path_tools.path_is_blocked(grid, points)
    grid.data[0, 5] = 100
    assert path_tools.path_is_blocked(grid, points)


def test_cells_to_points():
    grid = empty_grid()
    pts = path_tools.cells_to_points(grid, [(0, 0), (1, 2)])
    assert math.isclose(pts[1][0], 0.25)
    assert math.isclose(pts[1][1], 0.15)
