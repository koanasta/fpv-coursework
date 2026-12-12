import random
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from . import tf_tools
from .grid_map import GridMap
from .obstacles import choose_on_path, spawn_in_gazebo


class ObstacleSpawner(Node):

    def __init__(self):
        super().__init__("obstacle_spawner")

        self.declare_parameter("world", "maze")
        self.declare_parameter("trigger_goal", 1)
        self.declare_parameter("delay", 5.0)
        self.declare_parameter("size", 0.5)
        self.declare_parameter("height", 4.0)
        self.declare_parameter("seed", -1)
        self.declare_parameter("x", float("nan"))
        self.declare_parameter("y", float("nan"))
        self.declare_parameter("safety_margin", 0.7)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")

        self.world = self.get_parameter("world").value
        self.trigger_goal = self.get_parameter("trigger_goal").value
        self.delay = self.get_parameter("delay").value
        self.size = self.get_parameter("size").value
        self.height = self.get_parameter("height").value
        self.fixed_x = self.get_parameter("x").value
        self.fixed_y = self.get_parameter("y").value
        self.safety_margin = self.get_parameter("safety_margin").value
        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        seed = self.get_parameter("seed").value
        self.rng = random.Random(None if seed < 0 else seed)

        self.map_msg = None
        self.path = []
        self.goal = None
        self.goal_index = -1
        self.path_time = None
        self.spawned = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, map_qos)
        self.create_subscription(Path, "/planned_path", self.path_callback, 10)
        self.create_subscription(PoseStamped, "/current_goal", self.goal_callback, 10)
        self.event_pub = self.create_publisher(String, "/obstacle_event", 10)
        self.create_timer(0.5, self.check)

        self.get_logger().info(f"Dynamic obstacle will appear on the way to point "
                               f"{self.trigger_goal}")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def map_callback(self, msg):
        self.map_msg = msg

    def goal_callback(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.goal_index = int(round(msg.pose.position.z)) + 1

    def path_callback(self, msg):
        if msg.poses and self.goal_index == self.trigger_goal:
            self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            if self.path_time is None:
                self.path_time = self.now()

    def drone_position(self):
        return tf_tools.lookup_xy(self.tf_buffer, self.map_frame, self.base_frame)

    def check(self):
        if self.spawned or self.path_time is None or self.map_msg is None:
            return
        if self.now() - self.path_time < self.delay:
            return
        drone = self.drone_position()
        if drone is None:
            return

        if self.fixed_x == self.fixed_x and self.fixed_y == self.fixed_y:
            place = (self.fixed_x, self.fixed_y)
        else:
            grid = GridMap.from_msg(self.map_msg)
            place = choose_on_path(grid, self.path, drone, self.goal, self.rng,
                                   size=self.size, safety_margin=self.safety_margin)
        if place is None:
            self.get_logger().warn("No valid place for the obstacle on the path, trying later")
            self.path_time = self.now()
            return

        ok = spawn_in_gazebo(self.world, "dynamic_obstacle", place[0], place[1],
                             self.size, self.height)
        self.spawned = True
        text = (f"Dynamic obstacle at ({place[0]:.2f}, {place[1]:.2f}), drone at "
                f"({drone[0]:.2f}, {drone[1]:.2f}), spawned={ok}")
        self.get_logger().info(text)
        self.event_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleSpawner()
    try:
        while rclpy.ok() and not node.spawned:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def spawn_static():
    if len(sys.argv) < 3:
        print("usage: spawn_obstacle X Y [SIZE]")
        sys.exit(1)
    x, y = float(sys.argv[1]), float(sys.argv[2])
    size = float(sys.argv[3]) if len(sys.argv) > 3 else 0.5
    ok = spawn_in_gazebo("maze", "static_obstacle", x, y, size, 4.0)
    print(f"Static obstacle at ({x:.2f}, {y:.2f}), size {size} m, spawned={ok}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
