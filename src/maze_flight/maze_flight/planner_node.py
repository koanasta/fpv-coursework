import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from . import path_tools
from .grid_map import GridMap
from .planners import create_planner


class PlannerNode(Node):

    def __init__(self):
        super().__init__("planner_node")

        self.declare_parameter("planner", "dijkstra")
        self.declare_parameter("neighbours", 8)
        self.declare_parameter("heuristic_weight", 0.0)
        self.declare_parameter("safety_margin", 0.7)
        self.declare_parameter("unknown_cost", 2.0)
        self.declare_parameter("occupied_threshold", 65)
        self.declare_parameter("smoothing", path_tools.SMOOTHING_FULL)
        self.declare_parameter("replan_period", 1.0)
        self.declare_parameter("blocked_tolerance", 0.1)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")

        self.safety_margin = self.get_parameter("safety_margin").value
        self.unknown_cost = self.get_parameter("unknown_cost").value
        self.occupied_threshold = self.get_parameter("occupied_threshold").value
        self.smoothing = self.get_parameter("smoothing").value
        self.blocked_tolerance = self.get_parameter("blocked_tolerance").value
        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.planner = create_planner(
            self.get_parameter("planner").value,
            self.get_parameter("neighbours").value,
            self.unknown_cost,
            self.get_parameter("heuristic_weight").value,
        )

        self.map_msg = None
        self.goal = None
        self.goal_index = -1
        self.path_points = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, map_qos)
        self.create_subscription(PoseStamped, "/current_goal", self.goal_callback, 10)
        self.create_subscription(Empty, "/replan_request", self.replan_callback, 10)

        self.path_pub = self.create_publisher(Path, "/planned_path", 10)
        self.stats_pub = self.create_publisher(String, "/planner_stats", 10)
        self.inflated_pub = self.create_publisher(OccupancyGrid, "/inflated_map", map_qos)

        self.create_timer(self.get_parameter("replan_period").value, self.check_path)

        self.get_logger().info(
            f"Planner: {self.get_parameter('planner').value}, "
            f"neighbours {self.get_parameter('neighbours').value}, "
            f"safety margin {self.safety_margin:.2f} m, smoothing {self.smoothing}"
        )

    def map_callback(self, msg):
        self.map_msg = msg

    def goal_callback(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.goal_index = int(round(msg.pose.position.z))
        self.get_logger().info(
            f"New goal {self.goal_index + 1}: ({self.goal[0]:.2f}, {self.goal[1]:.2f})"
        )
        self.make_plan("new_goal")

    def replan_callback(self, msg):
        if self.goal is not None:
            self.make_plan("blocked")

    def current_position(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def inflated_grid(self):
        grid = GridMap.from_msg(self.map_msg, self.occupied_threshold)
        return grid.inflate(self.safety_margin)

    def make_plan(self, reason):
        if self.map_msg is None or self.goal is None:
            self.get_logger().warn("No map or goal yet, cannot plan")
            return
        position = self.current_position()
        if position is None:
            self.get_logger().warn("No transform map -> base_link, cannot plan")
            return

        grid = self.inflated_grid()
        start = grid.world_to_cell(*position)
        goal = grid.world_to_cell(*self.goal)
        if grid.is_occupied(*start):
            grid.clear_around(*start, 2)

        result = self.planner.plan(grid, start, goal)
        self.publish_inflated(grid)

        stats = {
            "reason": reason,
            "goal_index": self.goal_index,
            "found": result.found,
            "plan_time_ms": round(result.plan_time_ms, 2),
            "expanded": result.expanded,
            "length": 0.0,
            "straight": 0,
            "diagonal": 0,
            "turns": 0,
            "points": 0,
        }

        if not result.found:
            self.path_points = []
            self.publish_path([])
            self.stats_pub.publish(String(data=json.dumps(stats)))
            self.get_logger().warn(f"Path to goal {self.goal_index + 1} not found ({reason})")
            return

        straight, diagonal = path_tools.count_moves(result.cells)
        cells = path_tools.smooth_path(grid, result.cells, self.smoothing)
        points = path_tools.cells_to_points(grid, cells)
        points[0] = position
        points[-1] = self.goal

        stats["length"] = round(path_tools.path_length(points), 3)
        stats["straight"] = straight
        stats["diagonal"] = diagonal
        stats["turns"] = path_tools.count_turns(points)
        stats["points"] = len(points)

        self.path_points = points
        self.publish_path(points)
        self.stats_pub.publish(String(data=json.dumps(stats)))
        self.get_logger().info(
            f"Path to goal {self.goal_index + 1} ({reason}): {stats['length']:.2f} m, "
            f"{len(points)} points, expanded {result.expanded}, {result.plan_time_ms:.0f} ms"
        )

    def check_path(self):
        if self.goal is None or self.map_msg is None:
            return
        if not self.path_points:
            self.make_plan("retry")
            return
        position = self.current_position()
        if position is None:
            return
        grid = GridMap.from_msg(self.map_msg, self.occupied_threshold)
        grid = grid.inflate(max(0.0, self.safety_margin - self.blocked_tolerance))
        row, col = grid.world_to_cell(*position)
        grid.clear_around(row, col, 3)
        remaining = self.remaining_path(position)
        if path_tools.path_is_blocked(grid, remaining):
            self.get_logger().warn("Current path is blocked by a new obstacle, replanning")
            self.publish_path([])
            self.make_plan("blocked")

    def remaining_path(self, position):
        best = 0
        best_d = math.inf
        for i, p in enumerate(self.path_points):
            d = math.hypot(p[0] - position[0], p[1] - position[1])
            if d < best_d:
                best_d = d
                best = i
        rest = self.path_points[best + 1:]
        if not rest:
            return [self.path_points[-1]]
        return [self.path_points[best]] + rest

    def publish_path(self, points):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def publish_inflated(self, grid):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info = self.map_msg.info
        msg.data = [int(max(-1, min(100, v))) for v in grid.data.flatten()]
        self.inflated_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
