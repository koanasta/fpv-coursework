import rclpy.time


def lookup_xy(tf_buffer, map_frame, base_frame):
    try:
        t = tf_buffer.lookup_transform(map_frame, base_frame, rclpy.time.Time())
    except Exception:
        return None
    return t.transform.translation.x, t.transform.translation.y
