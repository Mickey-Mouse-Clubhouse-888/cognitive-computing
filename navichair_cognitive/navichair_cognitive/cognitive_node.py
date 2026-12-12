import json
import math
import os
import time
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from .knowledge_base import WorkingMemory
from .rule_reasoner import RuleBasedReasoner


class NaviChairCognitiveNode(Node):
    def __init__(self):
        super().__init__("navichair_cognitive_node")

        self.declare_parameter("robot_id", "navichair_01")
        self.declare_parameter("baseline_mode", False)
        self.declare_parameter("graph_file", "")

        robot_id = self.get_parameter("robot_id").get_parameter_value().string_value
        baseline_mode = self.get_parameter("baseline_mode").get_parameter_value().bool_value
        graph_file = self.get_parameter("graph_file").get_parameter_value().string_value

        if not graph_file:
            pkg_share = get_package_share_directory("navichair_cognitive")
            graph_file = os.path.join(pkg_share, "config", "hospital_graph.json")

        self.memory = WorkingMemory(graph_file, robot_id=robot_id)
        self.reasoner = RuleBasedReasoner(self.memory, baseline_mode=baseline_mode)

        # Sensor cache
        self.front_dist = 3.0
        self.side_clearance = 1.0
        self.last_logged_action = None
        self.last_reroute_time = 0.0
        self.goal_handle = None

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.decision_pub = self.create_publisher(String, "/cognitive_decision", 10)
        self.shared_obs_pub = self.create_publisher(String, "/shared_obstacles_out", 10)
        self.candidate_map_pub = self.create_publisher(String, "/candidate_map_update", 10)

        # Subscribers
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.create_subscription(String, "/destination_request", self.destination_callback, 10)
        self.create_subscription(String, "/shared_obstacles_in", self.shared_obstacle_callback, 10)
        self.create_subscription(Bool, "/emergency_stop", self.estop_callback, 10)

        # Nav2 Action Client
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # 5 Hz Cognitive Reasoning Loop (Perception -> Memory -> Reasoning -> Action)
        self.create_timer(0.2, self.cognitive_cycle)
        self.get_logger().info(
            f"NaviChair Cognitive Node started (robot_id={robot_id}, baseline_mode={baseline_mode})"
        )

    def scan_callback(self, msg: LaserScan):
        ranges = [
            r for r in msg.ranges
            if not math.isinf(r) and not math.isnan(r) and r >= msg.range_min
        ]
        if not ranges:
            return

        total = len(msg.ranges)
        # Front cone: +-25 degrees around index 0 (assuming 360-deg scan starting at -pi or 0)
        # Handle both [-pi, pi] (front at center) and [0, 2pi] (front at index 0)
        if msg.angle_min < -1.5:
            center = total // 2
            span = max(1, int(math.radians(25) / msg.angle_increment))
            front_slice = msg.ranges[max(0, center - span): min(total, center + span)]
            left_slice = msg.ranges[int(total * 0.65): int(total * 0.85)]
            right_slice = msg.ranges[int(total * 0.15): int(total * 0.35)]
        else:
            span = max(1, int(math.radians(25) / msg.angle_increment))
            front_slice = list(msg.ranges[:span]) + list(msg.ranges[-span:])
            left_slice = msg.ranges[int(total * 0.15): int(total * 0.35)]
            right_slice = msg.ranges[int(total * 0.65): int(total * 0.85)]

        valid_front = [r for r in front_slice if msg.range_min <= r <= msg.range_max]
        valid_sides = [r for r in (list(left_slice) + list(right_slice)) if msg.range_min <= r <= msg.range_max]

        self.front_dist = min(valid_front) if valid_front else 3.0
        self.side_clearance = min(valid_sides) if valid_sides else 1.0

    def odom_callback(self, msg: Odometry):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.memory.robot_pose = (px, py, yaw)

        # Check arrival if destination is set
        dest = self.memory.current_destination
        if dest and dest in self.memory.destinations and self.memory.navigation_state == "MOVING":
            target = self.memory.destinations[dest]
            if math.hypot(px - target["x"], py - target["y"]) < 0.25:
                self.memory.navigation_state = "ARRIVED"
                self.publish_decision_event("ARRIVED", f"Reached destination: {dest}.", {"destination": dest})

    def estop_callback(self, msg: Bool):
        self.memory.emergency_stop_active = msg.data
        if msg.data:
            self.halt_motors()
            self.get_logger().warn("PHYSICAL/SOFTWARE EMERGENCY STOP ACTIVATED!")

    def destination_callback(self, msg: String):
        dest_name = msg.data.strip()
        if dest_name not in self.memory.destinations:
            self.get_logger().error(f"Unknown destination '{dest_name}'. Valid: {list(self.memory.destinations.keys())}")
            return
        self.memory.current_destination = dest_name
        self.memory.navigation_state = "MOVING"
        self.send_nav2_goal(dest_name)

    def shared_obstacle_callback(self, msg: String):
        try:
            report = json.loads(msg.data)
            self.memory.ingest_shared_obstacle(report, self.now_sec())
        except json.JSONDecodeError:
            self.get_logger().warn("Invalid JSON received on /shared_obstacles_in")

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9 or time.time()

    def halt_motors(self):
        self.cmd_vel_pub.publish(Twist())

    def send_nav2_goal(self, dest_name: str):
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("Nav2 /navigate_to_pose server not active yet; running cognitive state without Nav2.")
            return

        target = self.memory.destinations[dest_name]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(target["x"])
        goal.pose.pose.position.y = float(target["y"])
        yaw = float(target.get("yaw", 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(f"Sending Nav2 goal -> {dest_name} ({target['x']}, {target['y']})")
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        handle = future.result()
        if handle and handle.accepted:
            self.goal_handle = handle

    def trigger_reroute(self):
        now = self.now_sec()
        if (now - self.last_reroute_time) < 5.0:
            return
        self.last_reroute_time = now
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if self.memory.current_destination:
            self.send_nav2_goal(self.memory.current_destination)

    def publish_decision_event(self, action: str, explanation: str, factors: dict):
        payload = {
            "robot_id": self.memory.robot_id,
            "map_version": self.memory.map_version,
            "destination": self.memory.current_destination,
            "action": action,
            "explanation": explanation,
            "factors": factors,
            "timestamp": round(self.now_sec(), 2),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.decision_pub.publish(msg)

    def cognitive_cycle(self):
        now = self.now_sec()
        self.memory.expire_stale_obstacles(now)
        active_obs = self.memory.update_local_obstacle(self.front_dist, now)

        decision = self.reasoner.decide(self.front_dist, self.side_clearance, active_obs, now)

        # Execute Action
        if decision.action in ("STOP", "WAIT", "REQUEST_ASSISTANCE"):
            self.halt_motors()
        elif decision.action == "REROUTE":
            self.trigger_reroute()

        # Share temporary obstacle report with central server
        if decision.share_obstacle and active_obs:
            obs_msg = String()
            obs_msg.data = json.dumps({
                "robot_id": self.memory.robot_id,
                "obstacle_id": active_obs.obstacle_id,
                "x": active_obs.x,
                "y": active_obs.y,
                "corridor": active_obs.corridor,
                "confidence": round(active_obs.confidence, 2),
                "status": active_obs.status,
                "timestamp": round(now, 2),
            })
            self.shared_obs_pub.publish(obs_msg)

        # Submit candidate permanent map update for admin review
        if decision.submit_candidate_map and active_obs:
            cand_msg = String()
            cand_msg.data = json.dumps({
                "robot_id": self.memory.robot_id,
                "base_map_version": self.memory.map_version,
                "x": active_obs.x,
                "y": active_obs.y,
                "corridor": active_obs.corridor,
                "persistence_s": round(active_obs.persistence_seconds, 1),
                "observations": active_obs.observation_count,
                "timestamp": round(now, 2),
            })
            self.candidate_map_pub.publish(cand_msg)

        # Log and publish decision whenever action changes (or every cycle for non-CONTINUE)
        if decision.action != self.last_logged_action or decision.action != "CONTINUE":
            self.last_logged_action = decision.action
            self.memory.navigation_state = decision.action
            self.publish_decision_event(decision.action, decision.explanation, decision.factors)
            self.get_logger().info(f"[{decision.action}] {decision.explanation}")


def main(args=None):
    rclpy.init(args=args)
    node = NaviChairCognitiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
