import json
import math
import os
from datetime import datetime

import rclpy
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from . import follower, safety, tf_tools
from .metrics import MissionLogger
from .mission_states import FLYING_STATES, MissionState
from .route import Mission, build_route, point_error, to_absolute

GUIDED_MODE = 4
LAND_MODE = 9


class MissionNode(Node):

    def __init__(self):
        super().__init__("mission_node")

        self.declare_parameter("route_code", "R08")
        self.declare_parameter("route_points_x", [0.0])
        self.declare_parameter("route_points_y", [0.0])
        self.declare_parameter("axis_direction", 1.0)
        self.declare_parameter("takeoff_altitude", 2.0)
        self.declare_parameter("max_speed", 0.7)
        self.declare_parameter("min_speed", 0.1)
        self.declare_parameter("slowdown_radius", 1.0)
        self.declare_parameter("lookahead", 0.6)
        self.declare_parameter("waypoint_tolerance", 0.2)
        self.declare_parameter("critical_distance", 0.35)
        self.declare_parameter("stop_distance", 0.6)
        self.declare_parameter("takeoff_timeout", 60.0)
        self.declare_parameter("segment_timeout", 240.0)
        self.declare_parameter("mission_timeout", 900.0)
        self.declare_parameter("path_wait_timeout", 30.0)
        self.declare_parameter("data_timeout", 3.0)
        self.declare_parameter("ready_timeout", 300.0)
        self.declare_parameter("hover_time", 3.0)
        self.declare_parameter("landing_timeout", 120.0)
        self.declare_parameter("stopping_timeout", 5.0)
        self.declare_parameter("stopped_speed", 0.1)
        self.declare_parameter("obstacle_sector_deg", 30.0)
        self.declare_parameter("safety_margin", 0.7)
        self.declare_parameter("smoothing", "until_no_change")
        self.declare_parameter("results_dir", "results")
        self.declare_parameter("run_tag", "run")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")

        self.p = {name: self.get_parameter(name).value for name in [
            "route_code", "axis_direction", "takeoff_altitude", "max_speed", "min_speed",
            "slowdown_radius", "lookahead", "waypoint_tolerance", "critical_distance",
            "stop_distance", "takeoff_timeout", "segment_timeout", "mission_timeout",
            "path_wait_timeout", "data_timeout", "ready_timeout", "hover_time",
            "landing_timeout", "stopping_timeout", "stopped_speed", "obstacle_sector_deg",
            "safety_margin", "smoothing", "run_tag", "map_frame", "base_frame",
        ]}
        self.offsets = build_route(self.get_parameter("route_points_x").value,
                                   self.get_parameter("route_points_y").value)
        self.p["route_offsets"] = self.offsets

        run_name = datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + self.p["run_tag"]
        results_dir = os.path.abspath(self.get_parameter("results_dir").value)
        self.log = MissionLogger(results_dir, run_name, clock=self.now)

        self.state = MissionState.WAIT_READY
        self.state_since = self.now()
        self.request_in_progress = False
        self.status = None
        self.odometry = None
        self.scan = None
        self.map_received = False
        self.last_map = None
        self.all_paths = []
        self.last_odom_time = None
        self.last_scan_time = None
        self.seen_armed = False
        self.mission = None
        self.start_position = None
        self.path = []
        self.command = (0.0, 0.0)
        self.finish_reason = ""
        self.success = False
        self.emergency = False
        self.next_prearm = 0.0
        self.last_wait_log = 0.0
        self.segment_started = None
        self.hover_started = None
        self.done = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Status, "/ap/v1/status", self.status_callback, 10)
        self.create_subscription(Odometry, "/odometry", self.odometry_callback, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, map_qos)
        self.create_subscription(Path, "/planned_path", self.path_callback, 10)
        self.create_subscription(String, "/planner_stats", self.stats_callback, 10)
        self.create_subscription(String, "/obstacle_event", self.obstacle_callback, 10)

        self.cmd_pub = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/current_goal", 10)
        self.replan_pub = self.create_publisher(Empty, "/replan_request", 10)

        self.prearm_client = self.create_client(Trigger, "/ap/v1/prearm_check")
        self.mode_client = self.create_client(ModeSwitch, "/ap/v1/mode_switch")
        self.arm_client = self.create_client(ArmMotors, "/ap/v1/arm_motors")
        self.takeoff_client = self.create_client(Takeoff, "/ap/v1/experimental/takeoff")

        self.create_timer(0.1, self.control_loop)
        self.info(f"Mission node started, route {self.p['route_code']}, "
                  f"{len(self.offsets)} points, results in {self.log.run_dir}")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def info(self, text):
        self.get_logger().info(text)
        self.log.event(self.state.value, text)

    def error(self, text):
        self.get_logger().error(text)
        self.log.event(self.state.value, "ERROR: " + text)

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f"State {self.state.value} -> {state.value}")
            self.log.event(state.value, f"state changed from {self.state.value}")
        self.state = state
        self.state_since = self.now()

    def time_in_state(self):
        return self.now() - self.state_since

    def status_callback(self, msg):
        self.status = msg
        if msg.armed:
            self.seen_armed = True

    def odometry_callback(self, msg):
        self.odometry = msg
        self.last_odom_time = self.now()

    def scan_callback(self, msg):
        self.scan = msg
        self.last_scan_time = self.now()
        if self.state in FLYING_STATES:
            self.log.update_lidar(safety.min_distance(msg.ranges, msg.range_min, msg.range_max))

    def map_callback(self, msg):
        self.map_received = True
        self.last_map = msg

    def stats_callback(self, msg):
        stats = json.loads(msg.data)
        if stats.get("found"):
            self.log.add_plan(stats)

    def obstacle_callback(self, msg):
        self.info(msg.data)

    def path_callback(self, msg):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not points:
            self.path = []
            if self.state == MissionState.FOLLOW:
                self.info("Planner cancelled the current path, stopping")
                self.send_velocity(0.0, 0.0)
                self.set_state(MissionState.WAIT_PATH)
            return
        if self.mission is None or self.mission.finished:
            return
        target = self.mission.current_target
        if point_error(points[-1], target) > 0.05:
            return
        self.path = points
        self.all_paths.append({"goal_index": self.mission.index, "time": round(self.now(), 2),
                               "points": [[round(x, 3), round(y, 3)] for x, y in points]})

    def position(self):
        xy = tf_tools.lookup_xy(self.tf_buffer, self.p["map_frame"], self.p["base_frame"])
        if xy is None:
            return None
        z = self.odometry.pose.pose.position.z if self.odometry else 0.0
        return xy[0], xy[1], z

    def yaw(self):
        if self.odometry is None:
            return 0.0
        return safety.yaw_from_quaternion(self.odometry.pose.pose.orientation)

    def horizontal_speed(self):
        if self.odometry is None:
            return 0.0
        v = self.odometry.twist.twist.linear
        return math.hypot(v.x, v.y)

    def send_velocity(self, vx, vy):
        self.command = (vx, vy)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        self.cmd_pub.publish(msg)

    def services_ready(self):
        return all(c.service_is_ready() for c in
                   [self.prearm_client, self.mode_client, self.arm_client, self.takeoff_client])

    def control_loop(self):
        if self.done:
            return
        position = self.position()
        if position is not None and self.state in FLYING_STATES:
            self.log.update_distance(position)
            lidar = None
            if self.scan is not None:
                lidar = safety.min_distance(self.scan.ranges, self.scan.range_min,
                                            self.scan.range_max)
            self.log.sample(position, self.command, lidar, self.state.value)

        if self.state in FLYING_STATES and not self.check_safety(position):
            return

        handler = getattr(self, "handle_" + self.state.value.lower())
        handler(position)

    def check_safety(self, position):
        now = self.now()
        if self.seen_armed and self.status is not None and not self.status.armed:
            self.error("Drone disarmed unexpectedly")
            self.finish(False, "unexpected disarm")
            return False
        if safety.is_stale(self.last_odom_time, now, self.p["data_timeout"]):
            self.emergency_land("odometry lost")
            return False
        if safety.is_stale(self.last_scan_time, now, self.p["data_timeout"]):
            self.emergency_land("LiDAR data lost")
            return False
        if position is None:
            self.emergency_land("transform map -> base_link lost")
            return False
        if self.log.mission_start is not None and \
                now - self.log.mission_start > self.p["mission_timeout"]:
            self.emergency_land("mission timeout")
            return False
        return True

    def handle_wait_ready(self, position):
        missing = []
        if not self.services_ready():
            missing.append("ArduPilot services")
        if self.status is None:
            missing.append("/ap/v1/status")
        if self.odometry is None:
            missing.append("/odometry")
        if self.scan is None:
            missing.append("/scan")
        if not self.map_received:
            missing.append("/map")
        if position is None:
            missing.append("TF map -> base_link")
        if not missing:
            self.info("All topics, services and transforms are ready")
            self.set_state(MissionState.PREARM)
            return
        if self.time_in_state() > self.p["ready_timeout"]:
            self.error("System is not ready: " + ", ".join(missing))
            self.finish(False, "system not ready")
            return
        if self.now() - self.last_wait_log > 10.0:
            self.last_wait_log = self.now()
            self.get_logger().info("Waiting for: " + ", ".join(missing))

    def handle_prearm(self, position):
        if self.request_in_progress or self.now() < self.next_prearm:
            return
        if self.time_in_state() > 180.0:
            self.error("Vehicle did not pass pre-arm checks")
            self.finish(False, "prearm failed")
            return
        self.request_in_progress = True
        future = self.prearm_client.call_async(Trigger.Request())
        future.add_done_callback(self.prearm_done)

    def prearm_done(self, future):
        self.request_in_progress = False
        try:
            response = future.result()
        except Exception as e:
            self.error(f"Pre-arm service failed: {e}")
            self.next_prearm = self.now() + 3.0
            return
        if response.success:
            self.info("Pre-arm check passed")
            self.set_state(MissionState.SET_GUIDED)
        else:
            self.next_prearm = self.now() + 3.0

    def handle_set_guided(self, position):
        if self.request_in_progress:
            return
        self.request_mode(GUIDED_MODE, self.guided_done)

    def request_mode(self, mode, callback):
        self.request_in_progress = True
        request = ModeSwitch.Request()
        request.mode = mode
        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)

    def guided_done(self, future):
        self.request_in_progress = False
        try:
            response = future.result()
        except Exception as e:
            self.error(f"Mode switch failed: {e}")
            self.finish(False, "mode switch failed")
            return
        if response.status and response.curr_mode == GUIDED_MODE:
            self.info("GUIDED mode enabled")
            self.set_state(MissionState.ARMING)
        else:
            self.error(f"GUIDED mode rejected, current mode {response.curr_mode}")
            self.finish(False, "mode switch rejected")

    def handle_arming(self, position):
        if self.request_in_progress:
            return
        self.request_in_progress = True
        request = ArmMotors.Request()
        request.arm = True
        future = self.arm_client.call_async(request)
        future.add_done_callback(self.arm_done)

    def arm_done(self, future):
        self.request_in_progress = False
        try:
            response = future.result()
        except Exception as e:
            self.error(f"Arm service failed: {e}")
            self.finish(False, "arm failed")
            return
        if response.result:
            self.info("Motors armed")
            self.set_state(MissionState.TAKEOFF)
        else:
            self.error("Arming rejected")
            self.finish(False, "arm rejected")

    def handle_takeoff(self, position):
        if self.request_in_progress:
            return
        self.request_in_progress = True
        request = Takeoff.Request()
        request.alt = float(self.p["takeoff_altitude"])
        future = self.takeoff_client.call_async(request)
        future.add_done_callback(self.takeoff_done)
        self.log.mission_start = self.now()

    def takeoff_done(self, future):
        self.request_in_progress = False
        try:
            response = future.result()
        except Exception as e:
            self.error(f"Takeoff service failed: {e}")
            self.emergency_land("takeoff failed")
            return
        if response.status:
            self.info(f"Taking off to {self.p['takeoff_altitude']:.1f} m")
            self.set_state(MissionState.CLIMBING)
        else:
            self.error("Takeoff rejected")
            self.emergency_land("takeoff rejected")

    def handle_climbing(self, position):
        altitude = position[2]
        target = self.p["takeoff_altitude"]
        if altitude < 0.9 * target:
            if self.time_in_state() > self.p["takeoff_timeout"]:
                self.emergency_land(f"takeoff timeout, altitude {altitude:.2f} m")
            return
        if self.hover_started is None:
            self.info(f"Altitude {altitude:.2f} m reached, hovering")
            self.hover_started = self.now()
            return
        if self.now() - self.hover_started < self.p["hover_time"]:
            return
        self.start_position = (position[0], position[1])
        targets = to_absolute(self.start_position, self.offsets, self.p["axis_direction"])
        self.mission = Mission(targets)
        self.info(f"Start position ({position[0]:.3f}, {position[1]:.3f})")
        for i, t in enumerate(targets):
            self.info(f"Point {i + 1}: ({t[0]:.3f}, {t[1]:.3f})")
        self.set_state(MissionState.NEXT_GOAL)

    def handle_next_goal(self, position):
        target = self.mission.current_target
        self.path = []
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.p["map_frame"]
        msg.pose.position.x = float(target[0])
        msg.pose.position.y = float(target[1])
        msg.pose.position.z = float(self.mission.index)
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.segment_started = self.now()
        self.info(f"Flying to point {self.mission.index + 1}: ({target[0]:.2f}, {target[1]:.2f})")
        self.set_state(MissionState.WAIT_PATH)

    def handle_wait_path(self, position):
        self.send_velocity(0.0, 0.0)
        if self.path and self.horizontal_speed() < 0.15:
            self.set_state(MissionState.FOLLOW)
            return
        if self.time_in_state() > self.p["path_wait_timeout"]:
            self.emergency_land("no path to the point")

    def handle_follow(self, position):
        target = self.mission.current_target
        xy = (position[0], position[1])
        distance = point_error(xy, target)

        if distance <= self.p["waypoint_tolerance"]:
            self.send_velocity(0.0, 0.0)
            self.set_state(MissionState.STOPPING)
            return

        if self.now() - self.segment_started > self.p["segment_timeout"]:
            self.emergency_land("segment timeout")
            return

        if not self.path:
            self.set_state(MissionState.WAIT_PATH)
            return

        vx, vy = follower.velocity_command(
            xy, self.path, target, self.p["max_speed"], self.p["min_speed"],
            self.p["slowdown_radius"], self.p["lookahead"])

        if self.scan is not None:
            closest = safety.min_distance(self.scan.ranges, self.scan.range_min,
                                          self.scan.range_max)
            ahead = safety.obstacle_ahead(self.scan, (vx, vy), self.yaw(),
                                          self.p["stop_distance"],
                                          math.radians(self.p["obstacle_sector_deg"]))
            if ahead or (closest is not None and closest < self.p["critical_distance"]):
                self.info(f"Obstacle detected by LiDAR ({closest:.2f} m), stopping and replanning")
                self.send_velocity(0.0, 0.0)
                self.path = []
                self.replan_pub.publish(Empty())
                self.set_state(MissionState.WAIT_PATH)
                return

        self.send_velocity(vx, vy)

    def handle_stopping(self, position):
        self.send_velocity(0.0, 0.0)
        if self.horizontal_speed() > self.p["stopped_speed"] and \
                self.time_in_state() < self.p["stopping_timeout"]:
            return
        target = self.mission.current_target
        index = self.mission.index
        error = self.mission.mark_reached((position[0], position[1]))
        self.log.add_waypoint(index + 1, target, position, error)
        self.info(f"Point {index + 1} reached, error {error:.3f} m")
        if self.mission.finished:
            self.info("All points reached, landing")
            self.set_state(MissionState.LANDING)
        else:
            self.set_state(MissionState.NEXT_GOAL)

    def emergency_land(self, reason):
        self.error(f"Emergency landing: {reason}")
        self.send_velocity(0.0, 0.0)
        self.emergency = True
        self.finish_reason = reason
        self.request_in_progress = False
        self.set_state(MissionState.LANDING)

    def handle_landing(self, position):
        if self.request_in_progress:
            return
        self.request_mode(LAND_MODE, self.land_done)

    def land_done(self, future):
        self.request_in_progress = False
        try:
            response = future.result()
        except Exception as e:
            self.error(f"LAND mode failed: {e}")
            return
        if response.status and response.curr_mode == LAND_MODE:
            self.info("LAND mode enabled")
            self.set_state(MissionState.WAIT_LANDED)
        else:
            self.error("LAND mode rejected, retrying")

    def handle_wait_landed(self, position):
        if self.status is not None and not self.status.armed:
            self.log.mission_end = self.now()
            self.info("Landed and disarmed")
            if self.emergency:
                self.finish(False, self.finish_reason)
            else:
                self.finish(True, "all points reached")
            return
        if self.time_in_state() > self.p["landing_timeout"]:
            self.error("Landing timeout")
            self.finish(False, "landing timeout")

    def handle_finished(self, position):
        pass

    def finish(self, success, reason):
        self.success = success
        self.finish_reason = reason
        self.set_state(MissionState.FINISHED)
        summary = self.log.save_summary(self.p, success, reason)
        self.log.save_map_and_paths(self.last_map, self.all_paths,
                                    self.mission.targets if self.mission else [])
        self.info(f"Mission finished: success={success}, reason: {reason}")
        self.info(f"Planned length {summary['planned_length_m']} m, travelled "
                  f"{summary['travelled_m']} m, time {summary['mission_time_s']} s, "
                  f"replans {summary['replans']}, min LiDAR {summary['min_lidar_m']} m")
        self.log.close()
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
