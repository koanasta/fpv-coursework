import math
import subprocess

from .follower import closest_segment
from .planners import DijkstraPlanner


def obstacle_sdf(name, x, y, size, height):
    return (
        f"<sdf version='1.9'><model name='{name}'><static>true</static>"
        f"<pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose><link name='link'>"
        f"<collision name='c'><geometry><box><size>{size} {size} {height}</size></box>"
        f"</geometry></collision><visual name='v'><geometry><box>"
        f"<size>{size} {size} {height}</size></box></geometry><material>"
        f"<diffuse>0.9 0.2 0.1 1</diffuse><ambient>0.9 0.2 0.1 1</ambient></material>"
        f"</visual></link></model></sdf>"
    )


def spawn_in_gazebo(world, name, x, y, size, height):
    sdf = obstacle_sdf(name, x, y, size, height).replace('"', '\\"')
    request = f'sdf: "{sdf}" name: "{name}" allow_renaming: true'
    result = subprocess.run(
        ["gz", "service", "-s", f"/world/{world}/create",
         "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", request],
        capture_output=True, text=True,
    )
    return "data: true" in result.stdout


def points_along_path(points, step):
    result = []
    for i in range(len(points) - 1):
        x1, y1 = points[i]
        x2, y2 = points[i + 1]
        length = math.hypot(x2 - x1, y2 - y1)
        n = max(1, int(length / step))
        for k in range(n):
            t = k / n
            result.append((x1 + (x2 - x1) * t, y1 + (y2 - y1) * t))
    result.append(points[-1])
    return result


def distance_to_occupied(grid, x, y, max_distance):
    row, col = grid.world_to_cell(x, y)
    cells = int(math.ceil(max_distance / grid.resolution))
    best = math.inf
    for dr in range(-cells, cells + 1):
        for dc in range(-cells, cells + 1):
            r, c = row + dr, col + dc
            if grid.in_bounds(r, c) and grid.data[r, c] >= grid.occupied_threshold:
                best = min(best, math.hypot(dr, dc) * grid.resolution)
    return best


def add_box(grid, x, y, size):
    result = grid.inflate(0.0)
    half = size / 2
    r0, c0 = result.world_to_cell(x - half, y - half)
    r1, c1 = result.world_to_cell(x + half, y + half)
    for r in range(r0, r1 + 1):
        for c in range(c0, c1 + 1):
            if result.in_bounds(r, c):
                result.data[r, c] = 100
    return result


def path_exists_with_box(grid, x, y, size, start, goal, safety_margin, extra=0.1):
    test = add_box(grid, x, y, size)
    test.data[test.data < 0] = 100
    test = test.inflate(safety_margin + extra)
    s = test.world_to_cell(*start)
    g = test.world_to_cell(*goal)
    test.clear_around(*s, 3)
    test.clear_around(*g, 3)
    return DijkstraPlanner().plan(test, s, g).found


def is_valid_place(grid, x, y, size, drone, goal, min_from_drone, min_from_goal,
                   min_from_wall):
    if math.hypot(x - drone[0], y - drone[1]) < min_from_drone:
        return False
    if math.hypot(x - goal[0], y - goal[1]) < min_from_goal:
        return False
    if distance_to_occupied(grid, x, y, min_from_wall + size) < min_from_wall + size / 2:
        return False
    return True


def path_ahead(path, drone):
    if len(path) < 2:
        return list(path)
    index = closest_segment(drone, path)
    return [drone] + path[index + 1:]


def choose_on_path(grid, path, drone, goal, rng, size=0.5, min_from_drone=1.5,
                   min_from_goal=1.0, min_from_wall=0.6, safety_margin=0.7):
    ahead = path_ahead(path, drone)
    candidates = [p for p in points_along_path(ahead, 0.1)
                  if is_valid_place(grid, p[0], p[1], size, drone, goal,
                                    min_from_drone, min_from_goal, min_from_wall)]
    rng.shuffle(candidates)
    for x, y in candidates[:20]:
        if path_exists_with_box(grid, x, y, size, drone, goal, safety_margin):
            return x, y
    return None
