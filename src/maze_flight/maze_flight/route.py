import math


def build_route(points_x, points_y):
    if len(points_x) != len(points_y):
        raise ValueError("points_x and points_y must have the same length")
    if len(points_x) < 4:
        raise ValueError("route must contain at least 4 points")
    return [(float(x), float(y)) for x, y in zip(points_x, points_y)]


def to_absolute(start, offsets, axis_direction=1.0):
    x0, y0 = start
    return [(x0 + axis_direction * dx, y0 + axis_direction * dy) for dx, dy in offsets]


def point_error(actual, target):
    return math.hypot(actual[0] - target[0], actual[1] - target[1])


def is_reached(actual, target, tolerance):
    return point_error(actual, target) <= tolerance


class Mission:

    def __init__(self, targets):
        self.targets = list(targets)
        self.index = 0
        self.errors = []

    @property
    def current_target(self):
        if self.finished:
            return None
        return self.targets[self.index]

    @property
    def finished(self):
        return self.index >= len(self.targets)

    def mark_reached(self, actual):
        error = point_error(actual, self.targets[self.index])
        self.errors.append(error)
        self.index += 1
        return error
