import json
import math
import time
from collections import deque
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class FrontierAutoExplorer(Node):
    """
    Autonomous Frontier-Based SLAM Explorer (Proposal IR-MAP-02 & IR-MAP-06).
    Finds boundaries between known free space and unknown space on /map,
    plans a collision-free path via grid BFS, and drives smoothly so
    slam_toolbox builds a sharp 2D map automatically.
    """

    def __init__(self):
        super().__init__("navichair_auto_explorer")

        self.declare_parameter("linear_speed", 0.20)
        self.declare_parameter("angular_speed", 0.28)
        self.declare_parameter("inflation_radius_m", 0.34)

        self.max_v = self.get_parameter("linear_speed").get_parameter_value().double_value
        self.max_w = self.get_parameter("angular_speed").get_parameter_value().double_value
        self.inflation_m = self.get_parameter("inflation_radius_m").get_parameter_value().double_value

        # TF2 for accurate map -> base_footprint pose during SLAM
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Latest sensor / map state
        self.map_msg: Optional[OccupancyGrid] = None
        self.odom_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.front_dist: float = 3.0
        self.left_dist: float = 3.0
        self.right_dist: float = 3.0

        # Planning & execution state
        self.path_world: List[Tuple[float, float]] = []
        self.current_goal: Optional[Tuple[float, float]] = None
        self.last_plan_time: float = 0.0
        self.last_progress_time: float = time.time()
        self.last_progress_xy: Tuple[float, float] = (0.0, 0.0)
        self.blacklisted_goals: List[Tuple[float, float, float]] = []  # (x, y, expire_time)
        self.recover_until: float = 0.0
        self.recover_turn_dir: float = 1.0
        self.done: bool = False
        self.no_frontier_count: int = 0

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/exploration_status", 10)

        self.create_subscription(OccupancyGrid, "/map", self.map_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)

        # 10 Hz control loop & 0.5 Hz status publisher
        self.create_timer(0.1, self.control_loop)
        self.create_timer(2.0, self.publish_status)

        self.get_logger().info(
            "Frontier Auto-Explorer started! Waiting for /map from slam_toolbox..."
        )

    def map_cb(self, msg: OccupancyGrid):
        self.map_msg = msg

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_pose = (p.x, p.y, yaw)

    def scan_cb(self, msg: LaserScan):
        total = len(msg.ranges)
        if total == 0:
            return
        if msg.angle_min < -1.5:
            center = total // 2
            span = max(1, int(math.radians(30) / msg.angle_increment))
            front = msg.ranges[max(0, center - span): min(total, center + span)]
            left = msg.ranges[int(total * 0.60): int(total * 0.85)]
            right = msg.ranges[int(total * 0.15): int(total * 0.40)]
        else:
            span = max(1, int(math.radians(30) / msg.angle_increment))
            front = list(msg.ranges[:span]) + list(msg.ranges[-span:])
            left = msg.ranges[int(total * 0.15): int(total * 0.40)]
            right = msg.ranges[int(total * 0.60): int(total * 0.85)]

        vf = [r for r in front if msg.range_min <= r <= msg.range_max]
        vl = [r for r in left if msg.range_min <= r <= msg.range_max]
        vr = [r for r in right if msg.range_min <= r <= msg.range_max]
        self.front_dist = min(vf) if vf else 3.0
        self.left_dist = min(vl) if vl else 3.0
        self.right_dist = min(vr) if vr else 3.0

    def get_robot_pose_in_map(self) -> Tuple[float, float, float]:
        try:
            t = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            p = t.transform.translation
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return (p.x, p.y, yaw)
        except Exception:
            return self.odom_pose

    def _is_blacklisted(self, wx: float, wy: float, now: float) -> bool:
        self.blacklisted_goals = [b for b in self.blacklisted_goals if b[2] > now]
        return any(math.hypot(wx - b[0], wy - b[1]) < 0.70 for b in self.blacklisted_goals)

    def plan_to_nearest_frontier(self, rx: float, ry: float) -> Tuple[List[Tuple[float, float]], int]:
        """
        1. Inflate obstacles on /map.
        2. Mark frontier cells (free cells adjacent to unknown -1).
        3. Run grid BFS from the robot's cell to find the shortest collision-free
           path to the nearest valid, non-blacklisted frontier.
        """
        msg = self.map_msg
        if msg is None:
            return [], 0

        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        grid = np.array(msg.data, dtype=np.int16).reshape((h, w))
        occupied = grid > 50
        unknown = grid == -1
        free = (grid >= 0) & (grid <= 25)

        # Inflate obstacles by robot radius + safety margin
        rad_cells = max(2, int(math.ceil(self.inflation_m / res)))
        inflated = occupied.copy()
        for dy in range(-rad_cells, rad_cells + 1):
            for dx in range(-rad_cells, rad_cells + 1):
                if dx * dx + dy * dy > rad_cells * rad_cells:
                    continue
                y0_s = max(0, -dy)
                y1_s = min(h, h - dy)
                x0_s = max(0, -dx)
                x1_s = min(w, w - dx)
                y0_d = max(0, dy)
                y1_d = min(h, h + dy)
                x0_d = max(0, dx)
                x1_d = min(w, w + dx)
                inflated[y0_d:y1_d, x0_d:x1_d] |= occupied[y0_s:y1_s, x0_s:x1_s]

        traversable = free & (~inflated)

        # Frontier mask: traversable cell with at least 2 unknown 8-neighbors (ignores 1-px wall cracks)
        unk_int = unknown.astype(np.int8)
        unk_neighbors = np.zeros_like(unk_int)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy == 0 and dx == 0:
                    continue
                y0_s, y1_s = max(0, -dy), min(h, h - dy)
                x0_s, x1_s = max(0, -dx), min(w, w - dx)
                y0_d, y1_d = max(0, dy), min(h, h + dy)
                x0_d, x1_d = max(0, dx), min(w, w + dx)
                unk_neighbors[y0_d:y1_d, x0_d:x1_d] += unk_int[y0_s:y1_s, x0_s:x1_s]
        frontier_mask = traversable & (unk_neighbors >= 2)

        frontier_count = int(np.count_nonzero(frontier_mask))
        if frontier_count == 0:
            return [], 0

        # Robot grid coordinates
        sc = int((rx - ox) / res)
        sr = int((ry - oy) / res)
        if not (0 <= sc < w and 0 <= sr < h):
            return [], frontier_count

        # If robot is slightly inside inflation margin, allow starting locally
        start_clear_r = rad_cells + 1
        r0, r1 = max(0, sr - start_clear_r), min(h, sr + start_clear_r + 1)
        c0, c1 = max(0, sc - start_clear_r), min(w, sc + start_clear_r + 1)
        local_trav = traversable.copy()
        local_trav[r0:r1, c0:c1] |= free[r0:r1, c0:c1]

        # BFS from (sr, sc) to nearest reachable frontier at least 0.65m away
        now = time.time()
        min_goal_cells = int(0.65 / res)
        visited = np.zeros((h, w), dtype=bool)
        parent = {}
        queue = deque([(sr, sc)])
        visited[sr, sc] = True
        goal_rc = None

        neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]

        while queue:
            cr, cc = queue.popleft()
            if frontier_mask[cr, cc]:
                if (cr - sr) ** 2 + (cc - sc) ** 2 >= min_goal_cells ** 2:
                    wx = ox + (cc + 0.5) * res
                    wy = oy + (cr + 0.5) * res
                    if not self._is_blacklisted(wx, wy, now):
                        goal_rc = (cr, cc)
                        break

            for dr, dc in neighbors:
                nr, nc = cr + dr, cc + dc
                if 0 <= nr < h and 0 <= nc < w and not visited[nr, nc] and local_trav[nr, nc]:
                    visited[nr, nc] = True
                    parent[(nr, nc)] = (cr, cc)
                    queue.append((nr, nc))

        if goal_rc is None:
            return [], frontier_count

        # Reconstruct path in world coordinates (subsampled every 3 cells)
        cells = []
        cur = goal_rc
        while cur != (sr, sc):
            cells.append(cur)
            cur = parent[cur]
        cells.reverse()

        waypoints = [
            (ox + (c + 0.5) * res, oy + (r + 0.5) * res)
            for idx, (r, c) in enumerate(cells)
            if idx % 3 == 0 or idx == len(cells) - 1
        ]
        return waypoints, frontier_count

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if self.done or self.map_msg is None:
            return

        now = time.time()
        rx, ry, ryaw = self.get_robot_pose_in_map()

        # 1. Recovery maneuver if stuck or too close to obstacle
        if now < self.recover_until:
            cmd = Twist()
            cmd.linear.x = -0.12 if self.front_dist < 0.45 else 0.0
            cmd.angular.z = self.recover_turn_dir * 0.38
            self.cmd_pub.publish(cmd)
            return

        # 2. Immediate front LiDAR safety check (never bump walls or boxes)
        if self.front_dist < 0.40:
            self.recover_turn_dir = 1.0 if self.left_dist >= self.right_dist else -1.0
            self.recover_until = now + 1.2
            self.path_world = []
            return

        # 3. Stuck detection (no movement > 0.12m for 6s)
        if math.hypot(rx - self.last_progress_xy[0], ry - self.last_progress_xy[1]) > 0.12:
            self.last_progress_xy = (rx, ry)
            self.last_progress_time = now
        elif (now - self.last_progress_time) > 6.0:
            if self.current_goal is not None:
                self.blacklisted_goals.append((self.current_goal[0], self.current_goal[1], now + 40.0))
                self.get_logger().warn(
                    f"Stuck near ({rx:.2f}, {ry:.2f}); blacklisting frontier and recovering..."
                )
            self.recover_turn_dir = 1.0 if self.left_dist >= self.right_dist else -1.0
            self.recover_until = now + 1.5
            self.path_world = []
            self.last_progress_time = now
            return

        # 4. Replan every 2.0s or when path is empty / reached
        need_plan = (
            not self.path_world
            or (now - self.last_plan_time) > 2.0
            or math.hypot(self.path_world[-1][0] - rx, self.path_world[-1][1] - ry) < 0.35
        )
        if need_plan:
            self.last_plan_time = now
            path, fcount = self.plan_to_nearest_frontier(rx, ry)
            if path:
                self.path_world = path
                self.current_goal = path[-1]
                self.no_frontier_count = 0
            else:
                self.path_world = []
                self.current_goal = None
                self._stop()
                self.no_frontier_count += 1
                if self.no_frontier_count == 2 and self.blacklisted_goals:
                    # Retry previously blacklisted frontiers once before finishing
                    self.blacklisted_goals.clear()
                    self.get_logger().info("Retrying skipped frontiers to maximize map coverage...")
                if self.no_frontier_count >= 3:
                    self._stop()
                    self.done = True
                    self.get_logger().info(
                        "[EXPLORATION COMPLETE] No reachable frontiers remain! "
                        "Save your map with: ros2 run nav2_map_server map_saver_cli -f ~/cognitive-computing-latest/cognitive-computing/navichair_sim/maps/scanned_hospital_map"
                    )
                    return
                return

        # 5. Pure-pursuit waypoint follower
        target = self.path_world[-1]
        for wx, wy in self.path_world:
            if math.hypot(wx - rx, wy - ry) >= 0.55:
                target = (wx, wy)
                break

        angle_to_target = math.atan2(target[1] - ry, target[0] - rx)
        err = math.atan2(math.sin(angle_to_target - ryaw), math.cos(angle_to_target - ryaw))

        cmd = Twist()
        if abs(err) > 0.55:
            # Rotate in place first for sharp corners
            cmd.linear.x = 0.0
            cmd.angular.z = max(-self.max_w, min(self.max_w, 1.4 * err))
        else:
            cmd.linear.x = self.max_v * max(0.35, math.cos(err))
            ang = 1.5 * err
            # Gentle side repulsion so it glides away from nearby walls/boxes without stopping
            if self.left_dist < 0.35:
                ang -= 0.25
            elif self.right_dist < 0.35:
                ang += 0.25
            cmd.angular.z = max(-self.max_w, min(self.max_w, ang))
        self.cmd_pub.publish(cmd)

    def publish_status(self):
        if self.map_msg is None:
            return
        grid = np.array(self.map_msg.data, dtype=np.int16)
        res = self.map_msg.info.resolution
        free_cells = int(np.count_nonzero((grid >= 0) & (grid <= 25)))
        explored_m2 = round(free_cells * res * res, 1)
        rx, ry, _ = self.get_robot_pose_in_map()
        floor_num = 2 if rx >= 4.0 else 1

        payload = {
            "status": "COMPLETE" if self.done else "EXPLORING",
            "explored_area_m2": explored_m2,
            "current_floor": floor_num,
            "robot_xy": [round(rx, 2), round(ry, 2)],
            "target_frontier": [round(self.current_goal[0], 2), round(self.current_goal[1], 2)]
            if self.current_goal
            else None,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)
        if not self.done:
            self.get_logger().info(
                f"[MAPPING] Floor {floor_num} | Explored: {explored_m2} m² | "
                f"Target frontier: {payload['target_frontier']}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = FrontierAutoExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
