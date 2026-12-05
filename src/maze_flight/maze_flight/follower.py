import math


def closest_segment(position, points):
    best_index = 0
    best_distance = math.inf
    for i in range(len(points) - 1):
        d = distance_to_segment(position, points[i], points[i + 1])
        if d < best_distance:
            best_distance = d
            best_index = i
    return best_index


def distance_to_segment(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq == 0.0:
        return math.hypot(p[0] - ax, p[1] - ay)
    t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def lookahead_point(position, points, lookahead):
    if len(points) == 1:
        return points[0]
    index = closest_segment(position, points)
    for i in range(index + 1, len(points)):
        if math.hypot(points[i][0] - position[0], points[i][1] - position[1]) >= lookahead:
            return points[i]
    return points[-1]


def speed_for_distance(distance, max_speed, min_speed, slowdown_radius):
    if slowdown_radius <= 0.0:
        return max_speed
    speed = max_speed * min(1.0, distance / slowdown_radius)
    return max(min_speed, min(speed, max_speed))


def velocity_command(position, points, goal, max_speed, min_speed, slowdown_radius, lookahead):
    target = lookahead_point(position, points, lookahead)
    dx = target[0] - position[0]
    dy = target[1] - position[1]
    distance = math.hypot(dx, dy)
    if distance < 1e-6:
        return 0.0, 0.0
    goal_distance = math.hypot(goal[0] - position[0], goal[1] - position[1])
    speed = speed_for_distance(goal_distance, max_speed, min_speed, slowdown_radius)
    speed = min(speed, distance / 0.5)
    return speed * dx / distance, speed * dy / distance
