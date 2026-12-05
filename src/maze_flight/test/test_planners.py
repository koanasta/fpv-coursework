import math

import numpy as np
import pytest

from maze_flight.grid_map import GridMap
from maze_flight.planners import AStarPlanner, DijkstraPlanner, create_planner


def empty_grid(rows=20, cols=20):
    return GridMap(np.zeros((rows, cols)), 0.1, 0.0, 0.0)


def cost_of(cells):
    total = 0.0
    for a, b in zip(cells, cells[1:]):
        total += math.sqrt(2.0) if a[0] != b[0] and a[1] != b[1] else 1.0
    return total


def test_straight_line():
    result = DijkstraPlanner().plan(empty_grid(), (0, 0), (0, 5))
    assert result.found
    assert result.cells[0] == (0, 0)
    assert result.cells[-1] == (0, 5)
    assert len(result.cells) == 6


def test_diagonal_path_is_optimal():
    result = DijkstraPlanner().plan(empty_grid(), (0, 0), (5, 5))
    assert len(result.cells) == 6
    assert abs(cost_of(result.cells) - 5 * math.sqrt(2.0)) < 1e-9


def test_four_neighbours_has_no_diagonal_moves():
    result = DijkstraPlanner(neighbours=4).plan(empty_grid(), (0, 0), (3, 3))
    for a, b in zip(result.cells, result.cells[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1


def test_start_equals_goal():
    result = DijkstraPlanner().plan(empty_grid(), (3, 3), (3, 3))
    assert result.cells == [(3, 3)]


def test_goes_around_wall():
    data = np.zeros((10, 10))
    data[0:8, 5] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    result = DijkstraPlanner().plan(grid, (0, 0), (0, 9))
    assert result.found
    for cell in result.cells:
        assert grid.is_free(*cell)
    assert max(r for r, _ in result.cells) >= 8


def test_no_corner_cutting():
    data = np.zeros((3, 3))
    data[0, 1] = 100
    data[1, 0] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    result = DijkstraPlanner().plan(grid, (0, 0), (1, 1))
    assert not result.found


def test_no_diagonal_past_single_corner():
    data = np.zeros((3, 3))
    data[0, 1] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    result = DijkstraPlanner().plan(grid, (0, 0), (1, 1))
    assert result.cells == [(0, 0), (1, 0), (1, 1)]


def test_no_path_when_closed():
    data = np.zeros((10, 10))
    data[:, 5] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    result = DijkstraPlanner().plan(grid, (0, 0), (0, 9))
    assert not result.found
    assert result.expanded > 0


def test_goal_in_obstacle():
    data = np.zeros((5, 5))
    data[4, 4] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    result = DijkstraPlanner().plan(grid, (0, 0), (4, 4))
    assert not result.found
    assert result.expanded == 0


def test_start_outside_map():
    result = DijkstraPlanner().plan(empty_grid(), (-1, 0), (3, 3))
    assert not result.found


def test_unknown_cells_are_more_expensive():
    data = np.zeros((5, 9))
    data[0:3, 1:8] = -1
    grid = GridMap(data, 0.1, 0.0, 0.0)
    result = DijkstraPlanner(unknown_cost=5.0).plan(grid, (0, 0), (0, 8))
    assert result.found
    assert any(r >= 3 for r, _ in result.cells)


def test_unknown_cells_allowed():
    data = np.full((5, 5), -1)
    grid = GridMap(data, 0.1, 0.0, 0.0)
    result = DijkstraPlanner(unknown_cost=2.0).plan(grid, (0, 0), (4, 4))
    assert result.found


def test_dijkstra_and_astar_same_cost():
    data = np.zeros((20, 20))
    data[3:17, 10] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    d = DijkstraPlanner().plan(grid, (10, 2), (10, 18))
    a = AStarPlanner().plan(grid, (10, 2), (10, 18))
    assert abs(cost_of(d.cells) - cost_of(a.cells)) < 1e-9
    assert a.expanded <= d.expanded


def test_plan_time_measured():
    result = DijkstraPlanner().plan(empty_grid(), (0, 0), (19, 19))
    assert result.plan_time_ms >= 0.0


def test_create_planner():
    assert isinstance(create_planner("dijkstra"), DijkstraPlanner)
    planner = create_planner("astar", neighbours=4, weight=1.5)
    assert isinstance(planner, AStarPlanner)
    assert planner.weight == 1.5


def test_create_unknown_planner():
    with pytest.raises(ValueError):
        create_planner("rrt")


def test_wrong_neighbours():
    with pytest.raises(ValueError):
        DijkstraPlanner(neighbours=6)


def test_dijkstra_heuristic_is_zero():
    assert DijkstraPlanner().heuristic((0, 0), (10, 10)) == 0.0


def test_astar_heuristics():
    assert AStarPlanner(neighbours=4).heuristic((0, 0), (3, 4)) == 7
    h = AStarPlanner(neighbours=8).heuristic((0, 0), (3, 4))
    assert abs(h - (1 + 3 * math.sqrt(2.0))) < 1e-9
