import math


def valid_ranges(ranges, range_min, range_max):
    result = []
    for r in ranges:
        if math.isfinite(r) and range_min < r < range_max:
            result.append(r)
    return result


def min_distance(ranges, range_min, range_max):
    values = valid_ranges(ranges, range_min, range_max)
    if not values:
        return None
    return min(values)


def min_distance_in_sector(ranges, angle_min, angle_increment, range_min, range_max,
                           direction, half_width):
    best = None
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min < r < range_max):
            continue
        angle = angle_min + i * angle_increment
        diff = math.atan2(math.sin(angle - direction), math.cos(angle - direction))
        if abs(diff) <= half_width:
            if best is None or r < best:
                best = r
    return best


def obstacle_ahead(scan, velocity_world, yaw, stop_distance, half_width=math.radians(30)):
    vx, vy = velocity_world
    if math.hypot(vx, vy) < 0.05:
        return False
    direction = math.atan2(vy, vx) - yaw
    d = min_distance_in_sector(scan.ranges, scan.angle_min, scan.angle_increment,
                               scan.range_min, scan.range_max, direction, half_width)
    return d is not None and d < stop_distance


def is_stale(last_time, now, timeout):
    if last_time is None:
        return True
    return now - last_time > timeout


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
