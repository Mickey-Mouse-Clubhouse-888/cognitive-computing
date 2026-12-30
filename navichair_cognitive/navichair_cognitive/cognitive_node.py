import json
import math
import os
import time
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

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

        # Sensor & localization state
        self.front_dist = 3.0
        self.side_clearance = 1.0
        self.has_map_pose = False
        self.last_logged_action = None
        self.last_reroute_time = 0.0
        self.reroute_attempts = 0
        self.max_reroute_attempts = 3
        self.goal_handle = None

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.decision_pub = self.create_publisher(String, "/cognitive_decision", 10)
        self.shared_obs_pub = self.create_publisher(String, "/shared_obstacles_out", 10)
        self.candidate_map_pub = self.create_publisher(String, "/candidate_map_update", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/destination_markers", 10)

        # Subscribers
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.amcl_pose_callback, 10)
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.create_subscription(String, "/destination_request", self.destination_callback, 10)
        self.create_subscription(String, "/shared_obstacles_in", self.shared_obstacle_callback, 10)
        self.create_subscription(Bool, "/emergency_stop", self.estop_callback, 10)

        # Nav2 Action Client
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # 5 Hz Cognitive Reasoning Loop (Perception -> Memory -> Reasoning -> Action)
        self.create_timer(0.2, self.cognitive_cycle)
        # 1 Hz RViz2 Destination Marker publisher
        self.create_timer(1.0, self.publish_destination_markers)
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

        if valid_front:
            self.front_dist = min(valid_front)
        elif self.front_dist < 0.40:
            # Blind-zone protection: object moved closer than LiDAR range_min (<0.12m) -> stay STOPPED
            self.front_dist = msg.range_min
        else:
            self.front_dist = 3.0
        self.side_clearance = min(valid_sides) if valid_sides else 1.0

    def _update_pose_from_geometry(self, pose) -> None:
        px = pose.position.x
        py = pose.position.y
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.memory.robot_pose = (px, py, yaw)

        # Detect floor transitions (Floor 1 <-> Floor 2)
        new_floor = self.memory.identify_floor(px, py)
        if new_floor != self.memory.current_floor:
            prev_floor = self.memory.current_floor
            self.memory.current_floor = new_floor
            msg_text = f"Transitioned from Floor {prev_floor} to Floor {new_floor} via Elevator."
            self.publish_decision_event(
                "FLOOR_CHANGE",
                msg_text,
                {"previous_floor": prev_floor, "current_floor": new_floor, "x": round(px, 2), "y": round(py, 2)},
            )
            self.get_logger().info(f"[FLOOR_CHANGE] {msg_text}")

        dest = self.memory.current_destination
        if dest and dest in self.memory.destinations and self.memory.navigation_state in ("MOVING", "REROUTING"):
            target = self.memory.destinations[dest]
            if math.hypot(px - float(target["x"]), py - float(target["y"])) < 0.25:
                self.memory.navigation_state = "ARRIVED"
                self.reroute_attempts = 0
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                    self.goal_handle = None
                self.publish_decision_event("ARRIVED", f"Reached destination: {dest}.", {"destination": dest})
                self.get_logger().info(f"[ARRIVED] Reached destination: {dest}.")

    def amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        self.has_map_pose = True
        self._update_pose_from_geometry(msg.pose.pose)

    def odom_callback(self, msg: Odometry):
        # Use /odom only as fallback before AMCL / Nav2 map-frame pose is available
        if not self.has_map_pose:
            self._update_pose_from_geometry(msg.pose.pose)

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
        self.reroute_attempts = 0
        self.last_logged_action = None
        # Clear stale local obstacle timers from previous journeys (keep shared fleet reports)
        self.memory.obstacles = {
            oid: obs for oid, obs in self.memory.obstacles.items()
            if obs.source_robot != self.memory.robot_id
        }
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
        if not self.nav_client.wait_for_server(timeout_sec=0.2):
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
        send_future = self.nav_client.send_goal_async(goal, feedback_callback=self._nav_feedback_cb)
        send_future.add_done_callback(self._goal_response_cb)

    def _nav_feedback_cb(self, feedback_msg):
        self.has_map_pose = True
        self._update_pose_from_geometry(feedback_msg.feedback.current_pose.pose)

    def _goal_response_cb(self, future):
        handle = future.result()
        if handle and handle.accepted:
            self.goal_handle = handle
            result_future = handle.get_result_async()
            result_future.add_done_callback(self._nav_result_cb)
        else:
            self.get_logger().warn("Nav2 rejected the goal.")

    def _nav_result_cb(self, future):
        res = future.result()
        if not res:
            return
        status = res.status
        dest = self.memory.current_destination
        if self.memory.navigation_state == "ARRIVED":
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.memory.navigation_state = "ARRIVED"
            self.reroute_attempts = 0
            self.goal_handle = None
            self.publish_decision_event("ARRIVED", f"Nav2 reached destination: {dest}.", {"destination": dest})
            self.get_logger().info(f"[ARRIVED] Nav2 succeeded for {dest}")
        elif status == GoalStatus.STATUS_ABORTED:
            self.goal_handle = None
            self.get_logger().warn(f"Nav2 aborted goal for {dest} (attempt {self.reroute_attempts}/{self.max_reroute_attempts}).")
            if self.reroute_attempts < self.max_reroute_attempts and dest:
                self.reroute_attempts += 1
                self.memory.navigation_state = "REROUTING"
                self.send_nav2_goal(dest)
            else:
                self.memory.navigation_state = "ASSIST_REQUESTED"
                self.publish_decision_event(
                    "REQUEST_ASSISTANCE",
                    f"Nav2 could not reach {dest} after {self.reroute_attempts} retries. Requesting assistance.",
                    {"destination": dest, "nav2_status": "ABORTED"},
                )

    def trigger_reroute(self):
        now = self.now_sec()
        if (now - self.last_reroute_time) < 5.0:
            return
        if self.reroute_attempts >= self.max_reroute_attempts:
            self.memory.navigation_state = "ASSIST_REQUESTED"
            self.halt_motors()
            return
        self.last_reroute_time = now
        self.reroute_attempts += 1
        # Keep active Nav2 goal running so MPPI & Navfn replan smoothly around corners
        # without resetting the trajectory optimizer mid-turn.
        if self.goal_handle is None and self.memory.current_destination:
            self.send_nav2_goal(self.memory.current_destination)

    def publish_decision_event(self, action: str, explanation: str, factors: dict):
        dest = self.memory.current_destination
        target_floor = (
            self.memory.destinations[dest].get("floor", 1)
            if dest and dest in self.memory.destinations
            else None
        )
        payload = {
            "robot_id": self.memory.robot_id,
            "map_version": self.memory.map_version,
            "current_floor": self.memory.current_floor,
            "target_floor": target_floor,
            "destination": dest,
            "action": action,
            "explanation": explanation,
            "factors": factors,
            "timestamp": round(self.now_sec(), 2),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.decision_pub.publish(msg)

    def publish_destination_markers(self):
        colors = [
            (0.15, 0.80, 0.25),  # Reception: Green
            (0.18, 0.52, 0.92),  # Ward A: Blue
            (0.10, 0.70, 0.82),  # Ward B: Cyan
            (0.88, 0.22, 0.32),  # Emergency: Red-Pink
            (0.94, 0.58, 0.08),  # Pharmacy: Orange
            (0.65, 0.25, 0.85),  # Consultation Room: Purple
            (0.06, 0.62, 0.55),  # F2 - ICU: Teal
            (0.88, 0.72, 0.08),  # F2 - Lab: Gold
        ]
        marker_array = MarkerArray()
        for idx, (name, cfg) in enumerate(self.memory.destinations.items()):
            r, g, b = colors[idx % len(colors)]
            x, y = float(cfg["x"]), float(cfg["y"])
            floor_num = cfg.get("floor", 1)

            # Cylinder pad on the floor (stamp=0 so RViz2 always renders regardless of sim_time)
            cyl = Marker()
            cyl.header.frame_id = "map"
            cyl.ns = "destination_zones"
            cyl.id = idx * 2
            cyl.type = Marker.CYLINDER
            cyl.action = Marker.ADD
            cyl.pose.position.x = x
            cyl.pose.position.y = y
            cyl.pose.position.z = 0.02
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = 0.60
            cyl.scale.y = 0.60
            cyl.scale.z = 0.04
            cyl.color.r = r
            cyl.color.g = g
            cyl.color.b = b
            cyl.color.a = 0.70
            marker_array.markers.append(cyl)

            # Floating text label above destination
            txt = Marker()
            txt.header.frame_id = "map"
            txt.ns = "destination_labels"
            txt.id = idx * 2 + 1
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = x
            txt.pose.position.y = y
            txt.pose.position.z = 0.70
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.28
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            txt.text = f"[F{floor_num}] {name}"
            marker_array.markers.append(txt)

        # Floor & Elevator zone identification banners in RViz2 (auto-positioned from graph config)
        f1_box = self.memory.floor_zones.get("1", {"x_min": -1.0, "x_max": 8.9, "y_max": 7.4})
        f2_box = self.memory.floor_zones.get("2", {"x_min": 8.9, "x_max": 14.5, "y_max": 6.5})
        elev = self.memory.corridor_zones.get("N_ELEVATOR", {"x": 8.93, "y": 3.04})
        zone_banners = [
            (100, (f1_box["x_min"] + f1_box["x_max"]) / 2.0, f1_box["y_max"] + 0.1, "FLOOR 1 - MAIN HOSPITAL", (0.85, 0.90, 1.0)),
            (101, (f2_box["x_min"] + f2_box["x_max"]) / 2.0, f2_box["y_max"] + 0.1, "FLOOR 2 - UPPER WING",    (0.30, 0.95, 1.0)),
            (102, float(elev["x"]), float(elev["y"]),                               "ELEVATOR (F1 <-> F2)",    (1.0,  0.88, 0.20)),
        ]
        for bid, bx, by, btext, (br, bg, bb) in zone_banners:
            bm = Marker()
            bm.header.frame_id = "map"
            bm.ns = "floor_banners"
            bm.id = bid
            bm.type = Marker.TEXT_VIEW_FACING
            bm.action = Marker.ADD
            bm.pose.position.x = bx
            bm.pose.position.y = by
            bm.pose.position.z = 0.95
            bm.pose.orientation.w = 1.0
            bm.scale.z = 0.36
            bm.color.r = br
            bm.color.g = bg
            bm.color.b = bb
            bm.color.a = 1.0
            bm.text = btext
            marker_array.markers.append(bm)

        self.marker_pub.publish(marker_array)

    def cognitive_cycle(self):
        now = self.now_sec()
        self.memory.expire_stale_obstacles(now)

        # Do not track local obstacles, override motors, or reroute when idle / already arrived
        if self.memory.navigation_state in ("IDLE", "ARRIVED"):
            return

        active_obs = self.memory.update_local_obstacle(self.front_dist, now)

        dist_to_goal = self.memory.distance_to_destination()
        decision = self.reasoner.decide(
            self.front_dist, self.side_clearance, active_obs, now, dist_to_goal=dist_to_goal
        )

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
            if decision.action != "CONTINUE":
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()