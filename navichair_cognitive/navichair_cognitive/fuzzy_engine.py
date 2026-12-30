import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl


class FuzzyNavigationController:
    def __init__(self):
        # 1. Antecedents (Inputs)
        self.distance = ctrl.Antecedent(np.arange(0.0, 3.01, 0.05), "distance")
        self.persistence = ctrl.Antecedent(np.arange(0.0, 20.1, 0.5), "persistence")
        self.clearance = ctrl.Antecedent(np.arange(0.0, 1.51, 0.05), "clearance")
        self.alt_route = ctrl.Antecedent(np.arange(0.0, 1.01, 0.05), "alt_route")

        # 2. Consequents (Action Priority Scores: 0 to 100)
        self.p_continue = ctrl.Consequent(np.arange(0, 101, 1), "p_continue")
        self.p_wait = ctrl.Consequent(np.arange(0, 101, 1), "p_wait")
        self.p_stop = ctrl.Consequent(np.arange(0, 101, 1), "p_stop")
        self.p_reroute = ctrl.Consequent(np.arange(0, 101, 1), "p_reroute")

        # Membership Functions - Distance (meters)
        self.distance["near"] = fuzz.trapmf(self.distance.universe, [0.0, 0.0, 0.35, 0.65])
        self.distance["medium"] = fuzz.trimf(self.distance.universe, [0.45, 0.95, 1.45])
        self.distance["far"] = fuzz.trapmf(self.distance.universe, [1.2, 1.7, 3.0, 3.0])

        # Membership Functions - Persistence (seconds)
        self.persistence["low"] = fuzz.trapmf(self.persistence.universe, [0.0, 0.0, 2.0, 5.0])
        self.persistence["moderate"] = fuzz.trimf(self.persistence.universe, [3.0, 6.5, 10.0])
        self.persistence["high"] = fuzz.trapmf(self.persistence.universe, [8.0, 12.0, 20.0, 20.0])

        # Membership Functions - Side Corridor Clearance (meters)
        self.clearance["narrow"] = fuzz.trapmf(self.clearance.universe, [0.0, 0.0, 0.28, 0.45])
        self.clearance["moderate"] = fuzz.trimf(self.clearance.universe, [0.35, 0.55, 0.80])
        self.clearance["wide"] = fuzz.trapmf(self.clearance.universe, [0.70, 0.95, 1.50, 1.50])

        # Membership Functions - Alternative Route Availability (0..1)
        self.alt_route["unavailable"] = fuzz.trapmf(self.alt_route.universe, [0.0, 0.0, 0.2, 0.4])
        self.alt_route["limited"] = fuzz.trimf(self.alt_route.universe, [0.3, 0.5, 0.7])
        self.alt_route["available"] = fuzz.trapmf(self.alt_route.universe, [0.6, 0.8, 1.0, 1.0])

        # Output Membership Functions (Low / Medium / High Priority)
        for out in (self.p_continue, self.p_wait, self.p_stop, self.p_reroute):
            out["low"] = fuzz.trimf(out.universe, [0, 0, 45])
            out["medium"] = fuzz.trimf(out.universe, [25, 50, 75])
            out["high"] = fuzz.trimf(out.universe, [55, 100, 100])

        # 3. Fuzzy Rules (Aligned with Proposal Section 4.3)
        rules = [
            # Near obstacle -> High Stop priority
            ctrl.Rule(self.distance["near"], (
                self.p_stop["high"], self.p_continue["low"], self.p_wait["medium"], self.p_reroute["low"]
            )),
            # Far obstacle & wide clearance -> High Continue priority
            ctrl.Rule(self.distance["far"] & self.clearance["wide"], (
                self.p_continue["high"], self.p_stop["low"], self.p_wait["low"], self.p_reroute["low"]
            )),
            # Far obstacle & moderate clearance -> Continue
            ctrl.Rule(self.distance["far"] & self.clearance["moderate"], (
                self.p_continue["high"], self.p_stop["low"], self.p_wait["low"], self.p_reroute["low"]
            )),
            # Far obstacle & narrow clearance -> Proceed cautiously
            ctrl.Rule(self.distance["far"] & self.clearance["narrow"], (
                self.p_continue["medium"], self.p_wait["low"], self.p_stop["low"], self.p_reroute["low"]
            )),
            # Medium distance & low persistence -> Wait for temporary object to pass
            ctrl.Rule(self.distance["medium"] & self.persistence["low"], (
                self.p_wait["high"], self.p_continue["low"], self.p_stop["low"], self.p_reroute["low"]
            )),
            # Medium distance & moderate persistence -> Wait or prepare to reroute
            ctrl.Rule(self.distance["medium"] & self.persistence["moderate"], (
                self.p_wait["medium"], self.p_reroute["medium"], self.p_continue["low"], self.p_stop["low"]
            )),
            # High persistence & alternative route available -> Reroute
            ctrl.Rule(self.persistence["high"] & self.alt_route["available"], (
                self.p_reroute["high"], self.p_wait["low"], self.p_continue["low"], self.p_stop["low"]
            )),
            # High persistence & alternative route limited -> Reroute with medium-high priority
            ctrl.Rule(self.persistence["high"] & self.alt_route["limited"], (
                self.p_reroute["high"], self.p_wait["low"], self.p_continue["low"], self.p_stop["medium"]
            )),
            # High persistence & no alternative route -> Stop (triggers Assistance in rule layer)
            ctrl.Rule(self.persistence["high"] & self.alt_route["unavailable"], (
                self.p_stop["high"], self.p_reroute["low"], self.p_wait["low"], self.p_continue["low"]
            )),
            # Narrow clearance at medium distance -> Wait/Stop safely
            ctrl.Rule(self.distance["medium"] & self.clearance["narrow"], (
                self.p_wait["high"], self.p_stop["medium"], self.p_continue["low"], self.p_reroute["low"]
            )),
        ]

        self.system = ctrl.ControlSystem(rules)
        self.sim = ctrl.ControlSystemSimulation(self.system)

    def evaluate(
        self, distance_m: float, persistence_s: float, clearance_m: float, alt_route_score: float
    ) -> dict:
        # Clamp inputs to universe bounds
        d = float(np.clip(distance_m, 0.0, 3.0))
        p = float(np.clip(persistence_s, 0.0, 20.0))
        c = float(np.clip(clearance_m, 0.0, 1.5))
        r = float(np.clip(alt_route_score, 0.0, 1.0))

        self.sim.input["distance"] = d
        self.sim.input["persistence"] = p
        self.sim.input["clearance"] = c
        self.sim.input["alt_route"] = r
        self.sim.compute()

        scores = {
            "CONTINUE": round(float(self.sim.output.get("p_continue", 50.0)), 2),
            "WAIT": round(float(self.sim.output.get("p_wait", 0.0)), 2),
            "STOP": round(float(self.sim.output.get("p_stop", 0.0)), 2),
            "REROUTE": round(float(self.sim.output.get("p_reroute", 0.0)), 2),
        }
        best_action = max(scores, key=scores.get)
        return {"action": best_action, "scores": scores}
