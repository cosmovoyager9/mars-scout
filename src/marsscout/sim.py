"""Mission loop: the rover follows a plan on the belief map while the simulator checks the truth.

`Mission` holds the decisions; `run_mission` moves the rover a cell's length per step, and the
ROS layer moves it in Gazebo instead. Each simulation step the rover senses the ground around
it (belief.reveal: line of sight from its mast camera), replans with D* Lite, lets the
helicopter scout if a strategy is set (a flight is instant on the rover's clock and is followed
by a replan), and drives one cell's length straight towards the furthest point of its route it
can reach in a straight line (planners.shortcut). If sensing shows that the rover itself stands
on no-go ground (a hazard seen late, right beside it, by its own cameras or in a helicopter
scan), it backs out along its own track first. It never steps onto ground that has not been
checked (hidden behind a crest, or with part of its surroundings out of sensing range): that
ground is blocked and the route planned again.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from marsscout.belief import Belief, CostBias, Truth, block, reveal, unchecked
from marsscout.planners import Cell, DStarLite, shortcut, smooth
from marsscout.scouting import Scout

Point = tuple[float, float]  # a position in cells: (row, col), not necessarily a cell centre


@dataclass
class MissionResult:
    track: list[Point] = field(default_factory=list)  # the rover's position after every step
    reached_goal: bool = False
    plans: int = 0  # planner calls, including the first
    planning_s: float = 0.0  # wall time of all planner calls, including the planner's map updates
    flights: list[list[Cell]] = field(default_factory=list)  # per flight: take-off, target, landing
    flown_m: float = 0.0
    bias_updates: int = 0  # times the cost of unseen ground was re-estimated (map correction only)
    blocked_cells: int = 0  # unchecked cells the rover refused to drive onto
    back_out_steps: int = 0  # steps driven backwards after a hazard turned up right beside the rover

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
    """One mission's decisions: sense, replan, scout. The caller moves the rover (`run_mission`, or a ROS
    node)."""

    def __init__(self, truth: Truth, belief: Belief, cfg: dict[str, Any]) -> None:
        self.truth, self.belief, self.cfg = truth, belief, cfg
        mission, cell_m = cfg["mission"], truth.terrain.cell_m
        belief.hidden_cost = mission["hidden_cost"]
        start = to_cell(mission["start_m"], cell_m)
        self.goal = to_cell(mission["goal_m"], cell_m)
        self.sensor_cells = mission["sensor_radius_m"] / cell_m
        self.shortcut_cells = round(mission["shortcut_reach_m"] / cell_m)
        self.planner = DStarLite(belief.cost, self.goal)
        self.scout = Scout(truth, start, cfg) if cfg["scouting"]["strategy"] != "none" else None
        self.eye_m = mission["mast_height_m"] if mission["line_of_sight"] else None
        self.bias = CostBias(belief) if mission["map_correction"] == "corrected" else None
        self.corrected_at = 0  # the step at which unseen ground was last re-estimated
        self.result = MissionResult(
            track=[(float(start[0]), float(start[1]))], reached_goal=start == self.goal
        )
        if self.scout:
            self.result.flights = self.scout.flights
        self.plan: list[Cell] = []  # the route on the grid, starting at the rover's cell
        self.retreat: int | None = None  # while backing out of no-go ground: the track point to return to
        self.plan_before_scan: list[Cell] = []  # the route as it was when the latest flight took off

    @property
    def position(self) -> Point:
        return self.result.track[-1]

    @property
    def cell(self) -> Cell:
        return cell_of(self.position)

    def learn(self, known: np.ndarray, changed: np.ndarray, flown: bool = False) -> None:
        """Pass changed costs to the planner. With map correction, unseen ground is re-estimated after
        every flight and every `correction_every_m` of driving."""
        self.planner.update(changed)
        if self.bias:
            self.bias.observe(self.belief, known)
            every = self.cfg["mission"]["correction_every_m"] / self.truth.terrain.cell_m
            if flown or self.result.steps - self.corrected_at >= every:
                self.corrected_at = self.result.steps
                self.bias.apply(self.belief)
                self.result.bias_updates += 1
                self.planner = DStarLite(
                    self.belief.cost, self.goal
                )  # every unseen cell changed: start afresh

    def replan(self) -> bool:
        tic = time.perf_counter()
        self.plan = self.planner.plan(self.cell)
        self.result.planning_s += time.perf_counter() - tic
        self.result.plans += 1
        return bool(self.plan)

    def think(self) -> bool:
        """Sense around the rover, replan, let the helicopter scout.

        False if no route is left on the belief: stop rather than drive into a known hazard.
        """
        self.learn(*reveal(self.belief, self.truth, self.cell, self.sensor_cells, self.eye_m))
        if not math.isfinite(self.belief.cost[self.cell]):
            return self.back_out()  # a hazard found so close that the rover's own place is no-go
        self.retreat = None
        if not self.replan():
            return False
        if self.scout:
            scanned = self.scout.step(self.belief, self.plan)
            self.result.flown_m = self.scout.heli.flown_m
            if scanned is not None:
                self.plan_before_scan = self.plan
                self.learn(*scanned, flown=True)
                if not math.isfinite(self.belief.cost[self.cell]):
                    return self.back_out()  # the scan found a hazard right beside the rover
                if not self.replan():
                    return False
        return self.check_next_step()

    def back_out(self) -> bool:
        """One step back along the track. False if there is nowhere left to back out to."""
        self.plan = []
        self.retreat = (len(self.result.track) - 1 if self.retreat is None else self.retreat) - 1
        self.result.back_out_steps += 1
        return self.retreat >= 0

    def check_next_step(self) -> bool:
        """The rover does not drive onto ground nobody has checked: if cells of unknown cost and hazard would
        be under its body after the next step, they are blocked and the route planned again. False if no
        route is left."""
        while unknown := unchecked(self.belief, cell_of(self.next_position())):
            self.planner.update(block(self.belief, unknown))
            self.result.blocked_cells += len(unknown)
            if not math.isfinite(self.belief.cost[self.cell]):
                return self.back_out()  # the block reaches the rover's own place: make room first
            if not self.replan():
                return False
        return True

    def aim(self) -> tuple[Point, int]:
        """The furthest point of the route that can be driven to in a straight line from where the rover is,
        and its place in the plan."""
        route = np.array(self.plan, dtype=np.int64)
        index = shortcut(self.belief.cost, *self.position, route, self.shortcut_cells)
        return (float(route[index, 0]), float(route[index, 1])), index

    def route(self) -> np.ndarray:
        """The way ahead as straight legs from where the rover is: points [row, col].
        (Back along its track, when backing out.)"""
        if self.retreat is not None:
            return np.array([self.position, self.result.track[self.retreat]])
        if len(self.plan) < 2:
            return np.array([self.position])
        _, index = self.aim()
        return np.vstack([[self.position], smooth(self.belief.cost, self.plan[index:], self.shortcut_cells)])

    def next_position(self, step_cells: float = 1.0) -> Point:
        """Where one step straight towards the aim point ends (or one step back along the track)."""
        if self.retreat is not None:
            return self.result.track[self.retreat]
        (row, col), (target, _) = self.position, self.aim()
        distance = math.dist((row, col), target)
        if distance <= step_cells:
            return target
        return row + step_cells * (target[0] - row) / distance, col + step_cells * (
            target[1] - col
        ) / distance

    def move_to(self, position: Point) -> None:
        """The rover is now at `position`."""
        self.result.track.append((float(position[0]), float(position[1])))
        self.result.reached_goal = self.cell == self.goal


def run_mission(truth: Truth, belief: Belief, cfg: dict[str, Any]) -> MissionResult:
    mission = Mission(truth, belief, cfg)
    while (
        mission.cell != mission.goal
        and mission.result.steps < cfg["mission"]["max_steps"]
        and mission.think()
    ):
        mission.move_to(mission.next_position())
    return mission.result
