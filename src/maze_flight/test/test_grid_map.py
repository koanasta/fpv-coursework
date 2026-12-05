import numpy as np

from maze_flight.grid_map import GridMap


def make_grid(rows=10, cols=10, resolution=0.1):
    return GridMap(np.zeros((rows, cols)), resolution, 0.0, 0.0)


def test_world_to_cell():
    grid = make_grid()
    assert grid.world_to_cell(0.05, 0.05) == (0, 0)
    assert grid.world_to_cell(0.35, 0.72) == (7, 3)


def test_world_to_cell_with_origin():
    grid = GridMap(np.zeros((10, 10)), 0.5, -2.0, -1.0)
    assert grid.world_to_cell(-2.0, -1.0) == (0, 0)
    assert grid.world_to_cell(0.1, 0.4) == (2, 4)


def test_negative_coordinates_use_floor():
    grid = make_grid()
    assert grid.world_to_cell(-0.01, -0.01) == (-1, -1)


def test_cell_to_world_is_cell_center():
    grid = make_grid()
    x, y = grid.cell_to_world(2, 3)
    assert abs(x - 0.35) < 1e-9
    assert abs(y - 0.25) < 1e-9


def test_round_trip():
    grid = GridMap(np.zeros((50, 50)), 0.1, -1.3, 2.2)
    for row, col in [(0, 0), (10, 20), (49, 49)]:
        assert grid.world_to_cell(*grid.cell_to_world(row, col)) == (row, col)


def test_out_of_bounds_is_occupied():
    grid = make_grid()
    assert grid.is_occupied(-1, 0)
    assert grid.is_occupied(0, 10)
    assert grid.is_free(5, 5)


def test_unknown_cell_is_not_occupied():
    data = np.zeros((5, 5))
    data[2, 2] = -1
    grid = GridMap(data, 0.1, 0.0, 0.0)
    assert grid.is_unknown(2, 2)
    assert grid.is_free(2, 2)
    assert not grid.is_unknown(1, 1)


def test_threshold():
    data = np.zeros((3, 3))
    data[0, 0] = 64
    data[1, 1] = 65
    grid = GridMap(data, 0.1, 0.0, 0.0)
    assert grid.is_free(0, 0)
    assert grid.is_occupied(1, 1)


def test_inflate_radius():
    data = np.zeros((21, 21))
    data[10, 10] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    inflated = grid.inflate(0.3)
    assert inflated.is_occupied(10, 13)
    assert inflated.is_occupied(13, 10)
    assert not inflated.is_occupied(10, 14)
    assert inflated.is_occupied(12, 12)
    assert not inflated.is_occupied(13, 13)


def test_inflate_does_not_change_original():
    data = np.zeros((11, 11))
    data[5, 5] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    grid.inflate(0.2)
    assert grid.is_free(5, 6)


def test_inflate_near_border():
    data = np.zeros((5, 5))
    data[0, 0] = 100
    inflated = GridMap(data, 0.1, 0.0, 0.0).inflate(0.1)
    assert inflated.is_occupied(0, 1)
    assert inflated.is_occupied(1, 0)
    assert inflated.is_free(2, 2)


def test_bigger_margin_blocks_more_cells():
    data = np.zeros((30, 30))
    data[15, :] = 100
    grid = GridMap(data, 0.1, 0.0, 0.0)
    small = np.sum(grid.inflate(0.6).data >= 65)
    large = np.sum(grid.inflate(0.8).data >= 65)
    assert large > small


def test_clear_around():
    data = np.full((7, 7), 100)
    grid = GridMap(data, 0.1, 0.0, 0.0)
    grid.clear_around(3, 3, 1)
    assert grid.is_free(3, 3)
    assert grid.is_free(2, 4)
    assert grid.is_occupied(1, 3)
