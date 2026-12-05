import math

SMOOTHING_OFF = "off"
SMOOTHING_ONCE = "once"
SMOOTHING_FULL = "until_no_change"


def path_length(points):
    total = 0.0
    for i in range(1, len(points)):
        total += math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
    return total


def count_moves(cells):
    straight = 0
    diagonal = 0
    for i in range(1, len(cells)):
        dr = abs(cells[i][0] - cells[i - 1][0])
        dc = abs(cells[i][1] - cells[i - 1][1])
        if dr == 1 and dc == 1:
            diagonal += 1
        elif dr + dc == 1:
            straight += 1
    return straight, diagonal


def remove_collinear(cells):
    if len(cells) <= 2:
        return list(cells)
    result = [cells[0]]
    for i in range(1, len(cells) - 1):
        d1 = (cells[i][0] - cells[i - 1][0], cells[i][1] - cells[i - 1][1])
        d2 = (cells[i + 1][0] - cells[i][0], cells[i + 1][1] - cells[i][1])
        if d1 != d2:
            result.append(cells[i])
    result.append(cells[-1])
    return result


def count_turns(points, angle_threshold_deg=1.0):
    turns = 0
    for i in range(1, len(points) - 1):
        a1 = math.atan2(points[i][1] - points[i - 1][1], points[i][0] - points[i - 1][0])
        a2 = math.atan2(points[i + 1][1] - points[i][1], points[i + 1][0] - points[i][0])
        diff = abs(math.degrees(math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))))
        if diff > angle_threshold_deg:
            turns += 1
    return turns


def line_is_free(grid, p1, p2):
    x1, y1 = grid.cell_to_world(*p1)
    x2, y2 = grid.cell_to_world(*p2)
    length = math.hypot(x2 - x1, y2 - y1)
    steps = max(1, int(math.ceil(length / (grid.resolution * 0.5))))
    for i in range(steps + 1):
        t = i / steps
        row, col = grid.world_to_cell(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t)
        if grid.is_occupied(row, col):
            return False
    return True


def smooth_once(grid, cells):
    if len(cells) <= 2:
        return list(cells), False
    result = [cells[0]]
    changed = False
    i = 1
    while i < len(cells) - 1:
        if line_is_free(grid, result[-1], cells[i + 1]):
            changed = True
        else:
            result.append(cells[i])
        i += 1
    result.append(cells[-1])
    return result, changed


def smooth_path(grid, cells, mode=SMOOTHING_FULL, max_iterations=100):
    result = remove_collinear(cells)
    if mode == SMOOTHING_OFF:
        return result
    if mode == SMOOTHING_ONCE:
        result, _ = smooth_once(grid, result)
        return result
    if mode == SMOOTHING_FULL:
        for _ in range(max_iterations):
            result, changed = smooth_once(grid, result)
            if not changed:
                break
        return result
    raise ValueError(f"unknown smoothing mode: {mode}")


def cells_to_points(grid, cells):
    return [grid.cell_to_world(r, c) for r, c in cells]


def path_is_blocked(grid, points):
    for i in range(1, len(points)):
        p1 = grid.world_to_cell(*points[i - 1])
        p2 = grid.world_to_cell(*points[i])
        if not line_is_free(grid, p1, p2):
            return True
    return False
