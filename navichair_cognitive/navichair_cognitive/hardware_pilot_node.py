import json
import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class CognitiveHardwarePilotNode(Node):
    """
    Map-free reactive hardware pilot driven directly by NaviChairCognitiveNode's
    Fuzzy Logic + Rule-Based AI decisions (/cognitive_decision).

    Safety guarantees:
      - Never moves until live /cognitive_decision messages are confirmed from cognitive_node
      - Re-sends /destination_request every 1s until cognitive_node wakes up
      - Hard-stops immediately if front_clearance < 0.30m
      - Logs Front/Left/Right/Back distances every 2s to easily verify lidar_yaw_offset_deg
    """

    def __init__(self):
        super().__init__("cognitive_hardware_pilot_node")

        self.declare_parameter("auto_start", True)
        self.declare_parameter("auto_loop_destinations", True)
        self.declare_parameter("default_destination", "Pharmacy")
        self.declare_parameter("cruise_speed_mps", 0.22)
        self.declare_parameter("reroute_turn_radps", 1.80)
        self.declare_parameter("centering_gain", 0.35)

        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.auto_loop = bool(self.get_parameter("auto_loop_destinations").value)
        self.default_destination = self.get_parameter("default_destination").value
        self.dest_cycle = ["Pharmacy", "Ward", "Consultation Room", "Reception"]
        self.dest_idx = 0
        self.cruise_speed = float(self.get_parameter("cruise_speed_mps").value)
        self.reroute_turn_speed = float(self.get_parameter("reroute_turn_radps").value)
        self.centering_gain = float(self.get_parameter("centering_gain").value)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.dest_pub = self.create_publisher(String, "/destination_request", 10)

        self.create_subscription(String, "/cognitive_decision", self.decision_callback, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)

        # Stay safely stopped until cognitive_node actually publishes its first decision
        self.current_action = "WAIT"
        self.received_first_decision = False
        self.last_dest_send_mono = 0.0
        self.has_scan = False

        self.front_clearance = 3.0
        self.left_clearance = 1.5
        self.right_clearance = 1.5
        self.back_clearance = 3.0
        self.locked_turn_dir: Optional[float] = None  # +1.0 left, -1.0 right during REROUTE

        self.create_timer(0.1, self.control_loop)   # 10 Hz pilot loop
        self.create_timer(2.0, self.log_sectors)    # 0.5 Hz orientation & AI status log
        self.get_logger().info(
            f"Cognitive Hardware Pilot ready (auto_start={self.auto_start}, "
            f"cruise_speed={self.cruise_speed:.2f} m/s) — waiting for /scan & /cognitive_decision..."
        )

    def scan_callback(self, msg: LaserScan):
        total = len(msg.ranges)
        if total == 0:
            return
        self.has_scan = True

        # Expect [-pi, pi) scan: index total//2 = 0 rad (Front),
        # index 0 / total-1 = +-pi (Back), 0.75*total = +pi/2 (Left), 0.25*total = -pi/2 (Right)
        center = total // 2
        span = max(1, int(math.radians(25) / msg.angle_increment))
        front_slice = msg.ranges[max(0, center - span): min(total, center + span)]
        left_slice = msg.ranges[int(total * 0.65): int(total * 0.85)]
        right_slice = msg.ranges[int(total * 0.15): int(total * 0.35)]
        back_slice = list(msg.ranges[:span]) + list(msg.ranges[-span:])

        valid_f = [r for r in front_slice if msg.range_min <= r <= msg.range_max]
        valid_l = [r for r in left_slice if msg.range_min <= r <= msg.range_max]
        valid_r = [r for r in right_slice if msg.range_min <= r <= msg.range_max]
        valid_b = [r for r in back_slice if msg.range_min <= r <= msg.range_max]

        if valid_f:
            self.front_clearance = min(valid_f)
        elif self.front_clearance < 0.40:
            self.front_clearance = msg.range_min
        else:
            self.front_clearance = 3.0
        self.left_clearance = min(valid_l) if valid_l else 3.0
        self.right_clearance = min(valid_r) if valid_r else 3.0
        self.back_clearance = min(valid_b) if valid_b else 3.0

    def decision_callback(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        action = payload.get("action", "")
        if action:
            self.received_first_decision = True
            if action != "REROUTE":
                self.locked_turn_dir = None
            if action == "ARRIVED" and self.auto_loop:
                self.dest_idx = (self.dest_idx + 1) % len(self.dest_cycle)
                next_dest = self.dest_cycle[self.dest_idx]
                req = String()
                req.data = next_dest
                self.dest_pub.publish(req)
                self.get_logger().info(f"Reached virtual waypoint -> cycling continuous test goal to '{next_dest}'")
                return
            self.current_action = action

    def log_sectors(self):
        if not self.has_scan:
            return
        self.get_logger().info(
            f"[LiDAR Sectors] Front={self.front_clearance:.2f}m | Left={self.left_clearance:.2f}m | "
            f"Right={self.right_clearance:.2f}m | Back={self.back_clearance:.2f}m | "
            f"AI={self.current_action} (ai_linked={self.received_first_decision})"
        )

    def control_loop(self):
        if not self.has_scan:
            return

        # Keep publishing destination every 1s until cognitive_node confirms with its first decision
        now_mono = time.monotonic()
        if self.auto_start and not self.received_first_decision:
            if (now_mono - self.last_dest_send_mono) >= 1.0:
                req = String()
                req.data = self.default_destination
                self.dest_pub.publish(req)
                self.last_dest_send_mono = now_mono
            self.cmd_pub.publish(Twist())
            return

        cmd = Twist()

        # Hard safety guard: never drive forward if an obstacle is < 0.30m directly ahead
        if self.front_clearance < 0.30 and self.current_action != "REROUTE":
            self.cmd_pub.publish(Twist())
            return

        if self.current_action in ("STOP", "WAIT", "REQUEST_ASSISTANCE", "ARRIVED"):
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        elif self.current_action == "REROUTE":
            if self.front_clearance >= 0.65:
                # Enough open space ahead to drive around instead of spinning endlessly in place
                self.locked_turn_dir = None
                cmd.linear.x = self.cruise_speed * 0.75
                diff = max(-0.6, min(0.6, self.left_clearance - self.right_clearance))
                cmd.angular.z = self.centering_gain * diff
            else:
                if self.locked_turn_dir is None:
                    self.locked_turn_dir = 1.0 if self.left_clearance >= self.right_clearance else -1.0
                    side_name = "LEFT" if self.locked_turn_dir > 0 else "RIGHT"
                    self.get_logger().info(
                        f"[AI REROUTE] Pivoting {side_name} around close obstacle "
                        f"(front={self.front_clearance:.2f}m, left={self.left_clearance:.2f}m, right={self.right_clearance:.2f}m)"
                    )
                cmd.linear.x = 0.0
                cmd.angular.z = self.locked_turn_dir * self.reroute_turn_speed

        elif self.current_action == "CONTINUE":
            speed_scale = min(1.0, max(0.45, (self.front_clearance - 0.35) / 1.0))
            cmd.linear.x = self.cruise_speed * speed_scale

            if min(self.left_clearance, self.right_clearance) < 1.0:
                diff = max(-0.6, min(0.6, self.left_clearance - self.right_clearance))
                cmd.angular.z = self.centering_gain * diff
            else:
                cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CognitiveHardwarePilotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
