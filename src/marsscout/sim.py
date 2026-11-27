"""Mission loop: the rover follows a plan on the belief map while the simulator checks the truth.

`Mission` holds the decisions; `run_mission` moves the rover a cell's length per step, and the
ROS layer moves it in Gazebo instead. Each simulation step the rover senses the ground around
it (belief.reveal: line of sight from its mast camera), replans (always, or only once its route
is blocked or has become costlier than planned by more than `replan_cost_rise`), lets the
helicopter scout if a strategy is set (a flight is instant on the rover's clock and is followed
by a replan), and drives one cell's length straight towards the furthest point of its route it
can reach in a straight line (planners.shortcut). If sensing shows that the rover itself stands
on no-go ground (a hazard seen late, right beside it), it backs out along its own track first.
It never steps onto ground its cameras could not check (hidden behind a crest): that ground is
blocked and the route planned again. A risk event is counted whenever the rover's
body would then be over a true hazard (closer to it than the rover's half-width).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from marsscout.belief import Belief, CostBias, Truth, block, reveal, unchecked
from marsscout.planners import PLANNERS, Cell, line_cost, path_cost, shortcut, smooth
from marsscout.scouting import Scout

Point = tuple[float, float]  # a position in cells: (row, col), not necessarily a cell centre
MAX_STRAYS = 5  # a rover carried onto known no-go ground this often gives up


@dataclass
class MissionResult:
    track: list[Point] = field(default_factory=list)  # the rover's position after every step
    reached_goal: bool = False
    risk_events: int = 0  # steps that ended with a true hazard under the rover's body
    plans: int = 0  # planner calls, including the first
    planning_s: float = 0.0  # wall time of all planner calls (for D* Lite: including its map updates)
    flights: list[list[Cell]] = field(default_factory=list)  # per flight: take-off, target, landing
    flown_m: float = 0.0
    bias_updates: int = 0  # times the cost of unseen ground was re-estimated (bias-corrected planning only)
    blocked_cells: int = 0  # hidden cells the rover refused to drive onto unchecked
    back_out_steps: int = 0  # steps driven backwards after a hazard turned up right beside the rover
    strays: int = 0  # times the rover found itself on ground it already knew to be no-go (it cannot follow its route there)

    @property
    def path(self) -> list[Cell]:
        """The cell the rover was in after every step."""
        return [cell_of(point) for point in self.track]

    @property
    def steps(self) -> int:
        return len(self.track) - 1

    @property
    def replans(self) -> int:
        return max(self.plans - 1, 0)


def cell_of(point: Point) -> Cell:
    return math.floor(point[0] + 0.5), math.floor(point[1] + 0.5)


def to_cell(point_m: list[float], cell_m: float) -> Cell:
    return round(point_m[0] / cell_m), round(point_m[1] / cell_m)


class Mission:
    """One mission's decisions: sense, replan, scout. The caller moves the rover (`run_mission`, or a ROS node)."""

    def __init__(self, truth: Truth, belief: Belief, cfg: dict[str, Any]) -> None:
        self.truth, self.belief, self.cfg = truth, belief, cfg
        mission, cell_m = cfg["mission"], truth.terrain.cell_m
        belief.hidden_cost = mission["hidden_cost"]
        start = to_cell(mission["start_m"], cell_m)
        self.goal = to_cell(mission["goal_m"], cell_m)
        self.sensor_cells = mission["sensor_radius_m"] / cell_m
        self.shortcut_cells = round(mission["shortcut_reach_m"] / cell_m)
        self.planner = PLANNERS[mission["planner"]](belief.cost, self.goal)
        self.scout = Scout(truth, start, cfg) if cfg["scouting"]["strategy"] != "none" else None
        self.bias = CostBias(belief) if mission["unseen_cost"] == "bias_corrected" else None
        self.result = MissionResult(track=[(float(start[0]), float(start[1]))], reached_goal=start == self.goal)
        if self.scout:
            self.result.flights = self.scout.flights
        self.plan: list[Cell] = []  # remaining route on the grid, starting at the rover's cell
        self.cost_to_go = np.zeros(0)  # per plan cell: what the route from there on was believed to cost when it was planned
        self.aim_index = 1  # the plan cell the rover is driving straight towards
        self.retreat: int | None = None  # while backing out of ground found to be no-go: the track point to return to
        self.plan_before_scan: list[Cell] = []  # the route as it was when the latest flight took off

    @property
    def position(self) -> Point:
        return self.result.track[-1]

    @property
    def cell(self) -> Cell:
        return cell_of(self.position)

    def learn(self, known: np.ndarray, changed: np.ndarray) -> None:
        """Pass changed costs to the planner; with bias correction, re-estimate unseen ground when it has drifted."""
        mission = self.cfg["mission"]
        self.planner.update(changed)
        if self.bias:
            self.bias.observe(self.belief, known)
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
        self.cost_to_go = np.array([path_cost(self.belief.cost, self.plan[i:]) for i in range(len(self.plan))]) if self.rise_matters else np.zeros(len(self.plan))
        self.aim_index = 1
        return bool(self.plan)

    @property
    def rise_matters(self) -> bool:
        return self.cfg["mission"]["replan_cost_rise"] != -math.inf

    def stale(self) -> bool:
        """No plan, a blocked plan, or (unless replanning at every step anyway) one that got costlier than planned by more than the tolerance."""
        if len(self.plan) < 2 or not self.rise_matters:
            return True
        believed = line_cost(self.belief.cost, *self.position, *self.plan[1]) + path_cost(self.belief.cost, self.plan[1:])
        return not math.isfinite(believed) or believed - self.cost_to_go[0] > self.cfg["mission"]["replan_cost_rise"]

    def think(self) -> bool:
        """Sense around the rover, replan if the route has gone stale, let the helicopter scout.

        False if no route is left on the belief: stop rather than drive into a known hazard.
        """
        strayed = self.retreat is None and not math.isfinite(self.belief.cost[self.cell])
        self.learn(*reveal(self.belief, self.truth, self.cell, self.sensor_cells, self.cfg["mission"]["mast_height_m"]))
        if not math.isfinite(self.belief.cost[self.cell]):
            # The rover's own place is no-go: a hazard found right beside it, or it was carried off its route. Back out the way it came.
            if strayed and not self.give_up_passage():
                return False
            return self.back_out()
        self.retreat = None
        if self.stale() and not self.replan():
            return False
        if self.scout:
            scanned = self.scout.step(self.belief, self.plan)
            self.result.flown_m = self.scout.heli.flown_m
            if scanned is not None:
                self.plan_before_scan = self.plan
                self.learn(*scanned)
                if not self.replan():
                    return False
        return self.check_next_step()

    def back_out(self) -> bool:
        """One step back along the track. False if there is nowhere left to back out to."""
        self.plan = []
        self.retreat = (len(self.result.track) - 1 if self.retreat is None else self.retreat) - 1
        self.result.back_out_steps += 1
        return self.retreat >= 0

    def give_up_passage(self) -> bool:
        """The rover is on ground it already knew to be no-go, so it could not hold its route here (a grid rover never
        does this; one driven by a real controller can). Block the free ground around it, so that the next route goes
        another way instead of trying the same passage again. False once this has happened too often: stop and fail."""
        self.result.strays += 1
        if self.result.strays > MAX_STRAYS:
            return False
        row, col = self.cell
        around = [(r, c) for r in range(row - 2, row + 3) for c in range(col - 2, col + 3)
                  if 0 <= r < self.belief.cost.shape[0] and 0 <= c < self.belief.cost.shape[1] and math.isfinite(self.belief.cost[r, c])]  # fmt: skip
        if around:
            self.planner.update(block(self.belief, around))
            self.result.blocked_cells += len(around)
        return True

    def check_next_step(self) -> bool:
        """The rover does not drive onto ground it could not check: if hidden ground would be under its body after
        the next step, that ground is blocked and the route planned again. False if no route is left."""
        while hidden := unchecked(self.belief, cell_of(self.next_position())):
            self.planner.update(block(self.belief, hidden))
            self.result.blocked_cells += len(hidden)
            if not math.isfinite(self.belief.cost[self.cell]):
                return self.back_out()  # the block reaches the rover's own place: make room first
            if not self.replan():
                return False
        return True

    def aim(self) -> Point:
        """The furthest point of the route that can be driven to in a straight line from where the rover is."""
        route = np.array(self.plan, dtype=np.int64)
        self.aim_index = shortcut(self.belief.cost, *self.position, route, self.shortcut_cells)
        row, col = route[self.aim_index]
        return float(row), float(col)

    def route(self) -> np.ndarray:
        """The way ahead as straight legs from where the rover is: points [row, col]. (Back along its track, when backing out.)"""
        if self.retreat is not None:
            return np.array([self.position, self.result.track[self.retreat]])
        if len(self.plan) < 2:
            return np.array([self.position])
        self.aim()
        return np.vstack([[self.position], smooth(self.belief.cost, self.plan[self.aim_index :], self.shortcut_cells)])

    def next_position(self, step_cells: float = 1.0) -> Point:
        """Where one step straight towards the aim point ends (or one step back along the track, when backing out)."""
        if self.retreat is not None:
            return self.result.track[self.retreat]
        (row, col), target = self.position, self.aim()
        distance = math.dist((row, col), target)
        if distance <= step_cells:
            return target
        return row + step_cells * (target[0] - row) / distance, col + step_cells * (target[1] - col) / distance

    def move_to(self, position: Point) -> None:
        """The rover is now at `position`: on a cell of its route, or on the straight line to the cell it aims at."""
        cell = cell_of(position)
        reached = self.plan[: self.aim_index + 1]
        keep = reached.index(cell) if cell in reached else self.aim_index - 1
        if self.plan:
            self.plan = [cell, *self.plan[keep + 1 :]]
            self.cost_to_go = self.cost_to_go[keep:].copy()
            if len(self.plan) > 1 and self.rise_matters:  # the driven stretch was already sensed: same cost now as when planned
                self.cost_to_go[0] = self.cost_to_go[1] + line_cost(self.belief.cost, *position, *self.plan[1])
            self.aim_index = max(1, self.aim_index - keep)
        self.result.track.append((float(position[0]), float(position[1])))
        self.result.risk_events += bool(self.truth.contact[cell])
        self.result.reached_goal = cell == self.goal


def run_mission(truth: Truth, belief: Belief, cfg: dict[str, Any]) -> MissionResult:
    mission = Mission(truth, belief, cfg)
    while mission.cell != mission.goal and mission.result.steps < cfg["mission"]["max_steps"] and mission.think():
        mission.move_to(mission.next_position())
    return mission.result
