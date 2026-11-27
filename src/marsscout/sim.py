"""Mission loop: the rover follows a plan on the belief map while the simulator checks the truth.

`Mission` holds the decisions; `run_mission` moves the rover one cell per step on the grid, and
the ROS layer moves it in Gazebo instead. Each simulation step the rover senses the ground around it (the truth replaces the
belief there), replans (always, or only once its route is blocked or has become costlier
than planned by more than `replan_cost_rise`), lets the helicopter scout if a strategy is
set (a flight is instant on the rover's clock and is followed by a replan), and moves one
cell (8-connected). A risk event is counted whenever it enters a cell that is hazardous
in the truth.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from marsscout.belief import Belief, CostBias, Truth, reveal
from marsscout.planners import PLANNERS, Cell, path_cost
from marsscout.scouting import Scout


@dataclass
class MissionResult:
    path: list[Cell] = field(default_factory=list)
    reached_goal: bool = False
    risk_events: int = 0
    plans: int = 0  # planner calls, including the first
    planning_s: float = 0.0  # wall time of all planner calls (for D* Lite: including its map updates)
    flights: list[list[Cell]] = field(default_factory=list)  # per flight: take-off, target, landing
    flown_m: float = 0.0
    bias_updates: int = 0  # times the cost of unseen ground was re-estimated (bias-corrected planning only)

    @property
    def steps(self) -> int:
        return len(self.path) - 1

    @property
    def replans(self) -> int:
        return max(self.plans - 1, 0)


def to_cell(point_m: list[float], cell_m: float) -> Cell:
    return round(point_m[0] / cell_m), round(point_m[1] / cell_m)


class Mission:
    """One mission's decisions: sense, replan, scout. The caller moves the rover (`run_mission`, or a ROS node)."""

    def __init__(self, truth: Truth, belief: Belief, cfg: dict[str, Any]) -> None:
        self.truth, self.belief, self.cfg = truth, belief, cfg
        mission, cell_m = cfg["mission"], truth.terrain.cell_m
        start = to_cell(mission["start_m"], cell_m)
        self.goal = to_cell(mission["goal_m"], cell_m)
        self.sensor_cells = mission["sensor_radius_m"] / cell_m
        self.planner = PLANNERS[mission["planner"]](belief.cost, self.goal)
        self.scout = Scout(truth, start, cfg) if cfg["scouting"]["strategy"] != "none" else None
        self.bias = CostBias(belief) if mission["unseen_cost"] == "bias_corrected" else None
        self.result = MissionResult(path=[start], reached_goal=start == self.goal)
        if self.scout:
            self.result.flights = self.scout.flights
        self.plan: list[Cell] = []  # remaining route, starting at the rover's cell
        self.planned_cost = 0.0  # what the remaining route was believed to cost when it was planned

    @property
    def cell(self) -> Cell:
        return self.result.path[-1]

    def learn(self, newly_seen: np.ndarray) -> None:
        """Pass newly seen cells to the planner; with bias correction, re-estimate unseen ground when it has drifted."""
        mission = self.cfg["mission"]
        self.planner.update(newly_seen)
        if self.bias:
            self.bias.observe(self.belief, newly_seen)
            if abs(self.bias.estimate() - self.bias.applied) > mission["bias_tolerance"]:
                self.bias.apply(self.belief)
                self.result.bias_updates += 1
                self.planner = PLANNERS[mission["planner"]](self.belief.cost, self.goal)  # every unseen cell changed: start afresh
                self.plan = []

    def replan(self) -> bool:
        tic = time.perf_counter()
        self.plan = self.planner.plan(self.cell)
        self.result.planning_s += time.perf_counter() - tic
        self.result.plans += 1
        self.planned_cost = path_cost(self.belief.cost, self.plan)
        return bool(self.plan)

    def think(self) -> bool:
        """Sense around the rover, replan if the route has gone stale, let the helicopter scout.

        False if no route is left on the belief: stop rather than drive into a known hazard.
        """
        self.learn(reveal(self.belief, self.truth, self.cell, self.sensor_cells))
        believed_cost = path_cost(self.belief.cost, self.plan)
        rise = believed_cost - self.planned_cost
        stale = not self.plan or not math.isfinite(believed_cost) or rise > self.cfg["mission"]["replan_cost_rise"]
        if stale and not self.replan():
            return False
        if self.scout:
            scanned = self.scout.step(self.belief, self.plan)
            self.result.flown_m = self.scout.heli.flown_m
            if scanned is not None:
                self.learn(scanned)
                if not self.replan():
                    return False
        return True

    def move_to(self, cell: Cell) -> None:
        """The rover is now on `cell`: normally the plan's next cell; anywhere else and the plan is dropped."""
        if len(self.plan) > 1 and cell == self.plan[1]:
            # The move just made was already sensed, so its cost is the same now as at planning time.
            self.planned_cost -= path_cost(self.belief.cost, self.plan[:2])
            self.plan = self.plan[1:]
        else:
            self.plan = []
        self.result.path.append(cell)
        self.result.risk_events += bool(self.truth.hazard[cell])
        self.result.reached_goal = cell == self.goal


def run_mission(truth: Truth, belief: Belief, cfg: dict[str, Any]) -> MissionResult:
    mission = Mission(truth, belief, cfg)
    while mission.cell != mission.goal and mission.result.steps < cfg["mission"]["max_steps"] and mission.think():
        mission.move_to(mission.plan[1])
    return mission.result
