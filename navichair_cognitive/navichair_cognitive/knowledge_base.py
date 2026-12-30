import json
import math
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass
class ObstacleRecord:
    obstacle_id: str
    x: float
    y: float
    corridor: str
    first_seen: float
    last_seen: float
    observation_count: int = 1
    source_robot: str = "navichair_01"
    confidence: float = 0.85
    status: str = "active"  # active, cleared, candidate_structural

    @property
    def persistence_seconds(self) -> float:
        return max(0.0, self.last_seen - self.first_seen)


class WorkingMemory:
    def __init__(self, graph_json_path: str, robot_id: str = "navichair_01"):
        self.robot_id = robot_id
        with open(graph_json_path, "r", encoding="utf-8") as f:
            data = json.load(f)

        self.map_version: str = data.get("map_version", "Hospital_Map_v2_2Floor")
        self.floor_zones: Dict[str, dict] = data.get("floor_zones", {})
        self.destinations: Dict[str, dict] = data["destinations"]
        self.graph: Dict[str, List[str]] = data["graph"]
        self.corridor_zones: Dict[str, dict] = data.get("corridor_zones", {})

        # Dynamic state
        self.robot_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.current_floor: int = 1
        self.current_destination: Optional[str] = None
        self.navigation_state: str = "IDLE"  # IDLE, MOVING, WAITING, REROUTING, STOPPED, ASSIST_REQUESTED, ARRIVED
        self.emergency_stop_active: bool = False

        # Tracked obstacles (local + shared)
        self.obstacles: Dict[str, ObstacleRecord] = {}
        self.candidate_updates_submitted: set = set()
        self.recent_decisions: deque = deque(maxlen=25)

    def identify_floor(self, x: float, y: float) -> int:
        """Identify which floor (1 or 2) a coordinate belongs to."""
        for floor_str, box in self.floor_zones.items():
            if (
                box["x_min"] <= x <= box["x_max"]
                and box["y_min"] <= y <= box["y_max"]
            ):
                return int(floor_str)
        return 2 if x >= 8.93 else 1

    def identify_corridor(self, x: float, y: float) -> str:
        for zone_name, cfg in self.corridor_zones.items():
            if math.hypot(x - cfg["x"], y - cfg["y"]) <= cfg["radius"]:
                return zone_name
        return "GENERAL_CORRIDOR"

    def estimate_obstacle_world_xy(self, front_dist: float) -> Tuple[float, float]:
        rx, ry, ryaw = self.robot_pose
        ox = rx + front_dist * math.cos(ryaw)
        oy = ry + front_dist * math.sin(ryaw)
        return round(ox, 2), round(oy, 2)

    def update_local_obstacle(self, front_dist: float, now: float) -> Optional[ObstacleRecord]:
        """Track obstacle persistence when an object is detected within 1.5m ahead."""
        if front_dist > 1.5:
            # Clear nearby local obstacle if path ahead opened up
            rx, ry, _ = self.robot_pose
            for obs in self.obstacles.values():
                if obs.source_robot == self.robot_id and obs.status == "active":
                    if math.hypot(obs.x - rx, obs.y - ry) < 1.6 and (now - obs.last_seen) > 2.0:
                        obs.status = "cleared"
            return None

        ox, oy = self.estimate_obstacle_world_xy(front_dist)
        corridor = self.identify_corridor(ox, oy)

        # Match against existing active obstacle within 0.45m
        for obs in self.obstacles.values():
            if obs.status == "active" and math.hypot(obs.x - ox, obs.y - oy) < 0.45:
                obs.x = round((obs.x + ox) / 2.0, 2)
                obs.y = round((obs.y + oy) / 2.0, 2)
                obs.last_seen = now
                obs.observation_count += 1
                obs.confidence = min(0.99, obs.confidence + 0.02)
                return obs

        obs_id = f"OBS_{int(now * 10) % 100000}"
        rec = ObstacleRecord(
            obstacle_id=obs_id,
            x=ox,
            y=oy,
            corridor=corridor,
            first_seen=now,
            last_seen=now,
            source_robot=self.robot_id,
        )
        self.obstacles[obs_id] = rec
        return rec

    def ingest_shared_obstacle(self, report: dict, now: float) -> None:
        """Store obstacle report received from central server / another robot."""
        if report.get("robot_id") == self.robot_id:
            return
        obs_id = report.get("obstacle_id", f"SHARED_{int(now)}")
        ox = float(report["x"])
        oy = float(report["y"])
        corridor = report.get("corridor") or self.identify_corridor(ox, oy)
        self.obstacles[obs_id] = ObstacleRecord(
            obstacle_id=obs_id,
            x=ox,
            y=oy,
            corridor=corridor,
            first_seen=float(report.get("timestamp", now)),
            last_seen=now,
            source_robot=report.get("robot_id", "navichair_02"),
            confidence=float(report.get("confidence", 0.75)),
            status=report.get("status", "active"),
        )

    def expire_stale_obstacles(self, now: float, ttl_seconds: float = 45.0) -> None:
        for obs in self.obstacles.values():
            if obs.status == "active" and (now - obs.last_seen) > ttl_seconds:
                obs.status = "cleared"

    def distance_to_destination(self) -> Optional[float]:
        dest = self.current_destination
        if not dest or dest not in self.destinations:
            return None
        target = self.destinations[dest]
        rx, ry, _ = self.robot_pose
        return math.hypot(rx - float(target["x"]), ry - float(target["y"]))

    def nearest_graph_node(self, x: float, y: float) -> str:
        """Pick the closest graph node using destination and corridor coordinates."""
        candidates: Dict[str, Tuple[float, float]] = {}
        for cfg in self.destinations.values():
            if "node" in cfg:
                candidates[cfg["node"]] = (float(cfg["x"]), float(cfg["y"]))
        for zone_name, cfg in self.corridor_zones.items():
            candidates[zone_name] = (float(cfg["x"]), float(cfg["y"]))

        return min(
            candidates.keys(),
            key=lambda n: math.hypot(x - candidates[n][0], y - candidates[n][1]),
        )

    def evaluate_alternative_route_score(self, blocked_corridor: str) -> float:
        """
        Returns 0.0 (Unavailable), 0.5 (Limited), or 1.0 (Available) using BFS
        on the hospital graph after removing active blocked corridors.
        """
        if not self.current_destination or self.current_destination not in self.destinations:
            return 1.0

        rx, ry, _ = self.robot_pose
        start_node = self.nearest_graph_node(rx, ry)
        goal_node = self.destinations[self.current_destination]["node"]

        blocked_nodes = {
            obs.corridor
            for obs in self.obstacles.values()
            if obs.status == "active" and obs.corridor in self.graph
        }
        if blocked_corridor in self.graph:
            blocked_nodes.add(blocked_corridor)

        # BFS excluding blocked corridors
        queue = deque([[start_node]])
        visited = {start_node}
        valid_paths = []
        while queue:
            path = queue.popleft()
            curr = path[-1]
            if curr == goal_node:
                valid_paths.append(path)
                continue
            for nxt in self.graph.get(curr, []):
                if nxt not in visited and nxt not in blocked_nodes:
                    visited.add(nxt)
                    queue.append(path + [nxt])

        if not valid_paths:
            return 0.0  # No safe alternative route exists
        if len(valid_paths) == 1 and len(valid_paths[0]) > 4:
            return 0.5  # Longer detour only
        return 1.0      # Clean alternative corridor available
