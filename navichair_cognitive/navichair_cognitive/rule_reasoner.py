from dataclasses import dataclass
from typing import Optional
from .fuzzy_engine import FuzzyNavigationController
from .knowledge_base import ObstacleRecord, WorkingMemory


@dataclass
class CognitiveDecision:
    action: str               # CONTINUE, WAIT, STOP, REROUTE, REQUEST_ASSISTANCE
    explanation: str          # Plain-language explanation for Web Dashboard (WEB-13)
    factors: dict             # Telemetry factors logged to FastAPI / SQLite
    share_obstacle: bool = False
    submit_candidate_map: bool = False


class RuleBasedReasoner:
    def __init__(self, memory: WorkingMemory, baseline_mode: bool = False):
        self.memory = memory
        self.fuzzy = FuzzyNavigationController()
        self.baseline_mode = baseline_mode  # True = simple fixed threshold (for evaluation comparison)

    def decide(
        self,
        front_dist: float,
        side_clearance: float,
        active_obs: Optional[ObstacleRecord],
        now: float,
        dist_to_goal: Optional[float] = None,
    ) -> CognitiveDecision:
        persistence_s = active_obs.persistence_seconds if active_obs else 0.0
        corridor = active_obs.corridor if active_obs else "CLEAR"
        alt_score = self.memory.evaluate_alternative_route_score(corridor)
        near_goal = dist_to_goal is not None and dist_to_goal < 0.55

        factors = {
            "front_distance_m": round(front_dist, 3),
            "side_clearance_m": round(side_clearance, 3),
            "persistence_s": round(persistence_s, 2),
            "corridor": corridor,
            "alt_route_score": alt_score,
            "dist_to_goal_m": round(dist_to_goal, 3) if dist_to_goal is not None else None,
            "mode": "BASELINE_THRESHOLD" if self.baseline_mode else "COGNITIVE_FUZZY_RULES",
        }

        # RULE 0 (Hard Safety Override - Proposal Section 4.3 & 4.6)
        # Allow slightly tighter clearance (0.22m) during final goal approach (<0.55m)
        hard_stop_limit = 0.22 if near_goal else 0.30
        if self.memory.emergency_stop_active or front_dist < hard_stop_limit:
            return CognitiveDecision(
                action="STOP",
                explanation=f"Hard safety stop triggered: obstacle at {front_dist:.2f}m (< {hard_stop_limit:.2f}m safety limit) or E-Stop active.",
                factors=factors,
                share_obstacle=(active_obs is not None),
            )

        # Optional Baseline Mode (Simple fixed distance stop for Section 10.1 comparison)
        if self.baseline_mode:
            if front_dist < 0.70:
                return CognitiveDecision(
                    action="STOP",
                    explanation=f"Baseline fixed-threshold stop: obstacle at {front_dist:.2f}m (< 0.70m).",
                    factors=factors,
                )
            return CognitiveDecision(
                action="CONTINUE",
                explanation="Baseline path clear (> 0.70m).",
                factors=factors,
            )

        # Evaluate Fuzzy Inference System
        fuzzy_out = self.fuzzy.evaluate(front_dist, persistence_s, side_clearance, alt_score)
        factors["fuzzy_scores"] = fuzzy_out["scores"]
        candidate_action = fuzzy_out["action"]

        # Check for Candidate Permanent Structural Change (Proposal Section 3.4C)
        submit_candidate = False
        if (
            active_obs
            and persistence_s >= 25.0
            and active_obs.observation_count >= 50
            and active_obs.obstacle_id not in self.memory.candidate_updates_submitted
        ):
            self.memory.candidate_updates_submitted.add(active_obs.obstacle_id)
            submit_candidate = True

        # RULE 1: No relevant obstacle -> CONTINUE
        if front_dist > 1.35 and side_clearance >= 0.40:
            return CognitiveDecision(
                action="CONTINUE",
                explanation=f"Path clear (obstacle distance {front_dist:.2f}m, corridor clearance {side_clearance:.2f}m).",
                factors=factors,
            )

        # RULE 2: Persistent blockage with NO safe alternative -> STOP + REQUEST_ASSISTANCE
        if persistence_s >= 8.0 and alt_score <= 0.1 and front_dist < 1.1:
            return CognitiveDecision(
                action="REQUEST_ASSISTANCE",
                explanation=(
                    f"Persistent blockage in {corridor} ({persistence_s:.1f}s) with no safe alternative route available. "
                    "Stopping wheelchair and requesting hospital staff assistance."
                ),
                factors=factors,
                share_obstacle=True,
                submit_candidate_map=submit_candidate,
            )

        # RULE 3: Persistent blockage WITH alternative route -> REROUTE (skip if already near goal)
        if not near_goal and (candidate_action == "REROUTE" or persistence_s >= 8.0) and alt_score > 0.1 and front_dist < 1.2:
            return CognitiveDecision(
                action="REROUTE",
                explanation=(
                    f"Obstacle in {corridor} persisted for {persistence_s:.1f}s at {front_dist:.2f}m. "
                    f"Alternative route available (score={alt_score}); requesting Nav2 dynamic replanning."
                ),
                factors=factors,
                share_obstacle=True,
                submit_candidate_map=submit_candidate,
            )

        # RULE 4: Temporary obstacle -> WAIT & monitor local costmap
        if candidate_action in ("WAIT", "STOP") and front_dist <= 1.35:
            return CognitiveDecision(
                action="WAIT",
                explanation=(
                    f"Temporary obstacle detected at {front_dist:.2f}m in {corridor} (persisted {persistence_s:.1f}s). "
                    "Waiting briefly while monitoring local costmap before rerouting."
                ),
                factors=factors,
                share_obstacle=(persistence_s >= 3.0),
            )

        # Default fallback -> CONTINUE
        return CognitiveDecision(
            action="CONTINUE",
            explanation=f"Proceeding cautiously (distance {front_dist:.2f}m, clearance {side_clearance:.2f}m).",
            factors=factors,
        )
