"""Scouting strategies: where the helicopter flies to look ahead for the rover.

A flight goes from where the helicopter stands straight to a target on the rover's planned
route, scanning the ground underneath, then on to the nearest landing pad it knows that is clear
of the rover's planned route: no closer to any of its cells (the rover's place and the goal
among them) than the rover's no-go distance plus the helicopter's own radius. Where it lands,
it is an obstacle for the rover (belief.park). A target
is only accepted if a pad known *before* take-off is within reach afterwards; pads found by
the scan itself can only make the landing leg shorter. The helicopter flies whenever its
battery is full, so every strategy gets the same number of chances. If no target is in
reach, it hops to a known pad nearer the unseen part of the plan, so it cannot be left behind.

Strategies differ only in the target:
  - fixed_lookahead: the point a fixed distance ahead of the rover on its plan.
  - most_unseen:     the point whose flight would pass over the most unseen cells of the plan.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.ndimage import distance_transform_edt

from marsscout.belief import Belief, Truth, park, reveal_along
from marsscout.helicopter import Helicopter, can_fly, fly, known_pads, recharge, safe_pads
from marsscout.planners import Cell


@dataclass
class PadMap:
    """Nearest known landing pad for every cell of the square a flight can reach."""

    corner: Cell
    nearest: np.ndarray  # [2, rows, cols]: row and column of the nearest pad, relative to corner

    def covers(self, cell: Cell) -> bool:
        row, col = cell[0] - self.corner[0], cell[1] - self.corner[1]
        return 0 <= row < self.nearest.shape[1] and 0 <= col < self.nearest.shape[2]

    def pad_near(self, cell: Cell) -> Cell:
        row, col = self.nearest[:, cell[0] - self.corner[0], cell[1] - self.corner[1]]
        return int(row) + self.corner[0], int(col) + self.corner[1]


def pad_map(
    pads: np.ndarray, belief: Belief, center: Cell, heli_cfg: dict[str, Any], plan: list[Cell]
) -> PadMap | None:
    """Known pads within flight range of center and clear of the rover's plan; None if there are none."""
    reach = int(heli_cfg["max_range_m"] / belief.terrain.cell_m)
    rows, cols = pads.shape
    box = (
        slice(max(0, center[0] - reach), min(rows, center[0] + reach + 1)),
        slice(max(0, center[1] - reach), min(cols, center[1] + reach + 1)),
    )
    known = known_pads(pads[box], belief.known[box], belief.terrain.cell_m, heli_cfg)
    on_plan = np.zeros(known.shape, dtype=bool)
    plan_rows, plan_cols = (np.array(plan) - (box[0].start, box[1].start)).T
    inside = (plan_rows >= 0) & (plan_rows < known.shape[0]) & (plan_cols >= 0) & (plan_cols < known.shape[1])
    on_plan[plan_rows[inside], plan_cols[inside]] = True
    if on_plan.any():
        keep_off_m = (
            belief.footprint["half_width_m"] + belief.footprint["safety_margin_m"] + heli_cfg["radius_m"]
        )
        known &= distance_transform_edt(~on_plan) * belief.terrain.cell_m > keep_off_m
    if not known.any():
        return None
    nearest = distance_transform_edt(~known, return_distances=False, return_indices=True)
    return PadMap((box[0].start, box[1].start), nearest)


def plan_lengths_m(plan: list[Cell], cell_m: float) -> np.ndarray:
    """Distance driven along the plan up to each of its cells."""
    steps = np.hypot(*np.diff(np.array(plan), axis=0).T)
    return cell_m * np.concatenate([[0.0], np.cumsum(steps)])


def unseen_under_flight(
    belief: Belief, plan: np.ndarray, takeoff: Cell, target: Cell, radius_cells: float
) -> int:
    """How many unseen cells of the plan a straight scan from takeoff to target would pass over."""
    a, b = np.array(takeoff, dtype=float), np.array(target, dtype=float)
    leg = b - a
    along = np.clip((plan - a) @ leg / max(leg @ leg, 1e-9), 0.0, 1.0)
    off_track = np.hypot(*(plan - (a + along[:, None] * leg)).T)
    under = plan[off_track <= radius_cells]
    return int((~belief.known[under[:, 0], under[:, 1]]).sum())


def candidate_targets(
    strategy: str, belief: Belief, plan: list[Cell], heli: Helicopter, cfg: dict[str, Any]
) -> list[Cell]:
    """Targets on the plan, best first. A flight that would pass over no unseen part of the plan is never
    worth it."""
    cell_m = belief.terrain.cell_m
    spacing = round(cfg["scouting"]["candidate_spacing_m"] / cell_m)
    plan_cells = np.array(plan)
    radius = cfg["helicopter"]["scan_radius_m"] / cell_m

    def gain(target: Cell) -> float:
        return unseen_under_flight(belief, plan_cells, heli.cell, target, radius)

    if strategy == "fixed_lookahead":
        last = (
            int(np.searchsorted(plan_lengths_m(plan, cell_m), cfg["scouting"]["lookahead_m"], side="right"))
            - 1
        )
        # The look-ahead point, then nearer ones in case it is out of reach.
        return [target for target in plan[last:0:-spacing] if gain(target) > 0.0]
    if strategy == "most_unseen":
        scored = [(gain(target), target) for target in plan[spacing::spacing]]
        return [target for score, target in sorted(scored, reverse=True) if score > 0.0]
    raise ValueError(f"unknown scouting strategy {strategy!r}")


class Scout:
    """The helicopter and its strategy; call step() once per rover step."""

    def __init__(self, truth: Truth, start: Cell, cfg: dict[str, Any]) -> None:
        self.truth, self.cfg, self.heli_cfg = truth, cfg, cfg["helicopter"]
        self.pads = safe_pads(truth, self.heli_cfg)
        self.heli = Helicopter(cell=start, battery_s=self.heli_cfg["max_flight_s"])
        self.flights: list[list[Cell]] = []  # take-off, target, landing

    def step(self, belief: Belief, plan: list[Cell]) -> tuple[np.ndarray, np.ndarray] | None:
        """Recharge; with a full battery, fly if a target is in reach. Returns what a flight's scan revealed
        (belief.reveal_along)."""
        heli, cell_m = self.heli, self.truth.terrain.cell_m
        recharge(heli, self.heli_cfg)
        if heli.battery_s < self.heli_cfg["max_flight_s"]:
            return None
        pads = pad_map(self.pads, belief, heli.cell, self.heli_cfg, plan)
        if pads is None:
            return None
        targets = candidate_targets(self.cfg["scouting"]["strategy"], belief, plan, heli, self.cfg)
        target = next(
            (
                t
                for t in targets
                if pads.covers(t) and can_fly(heli, [t, pads.pad_near(t)], cell_m, self.heli_cfg)
            ),
            None,
        )
        radius = self.heli_cfg["scan_radius_m"] / cell_m
        if target is None:
            # Nothing worth scanning is in reach (typically the rover has driven on): hop after it instead.
            target = landing = self.catch_up_pad(belief, plan, pads)
            if landing is None:
                return None
            revealed = [reveal_along(belief, self.truth, [heli.cell, landing], radius)]
        else:
            revealed = [reveal_along(belief, self.truth, [heli.cell, target], radius)]
            landing = pad_map(self.pads, belief, heli.cell, self.heli_cfg, plan).pad_near(
                target
            )  # the scan may have found a nearer pad
            revealed.append(reveal_along(belief, self.truth, [target, landing], radius))
        self.flights.append([heli.cell, target, landing])
        fly(heli, [target, landing], cell_m, self.heli_cfg)
        known, changed = zip(*revealed)
        return np.concatenate(known), np.unique(np.concatenate([*changed, park(belief, landing)]))

    def catch_up_pad(self, belief: Belief, plan: list[Cell], pads: PadMap) -> Cell | None:
        """A known pad in reach that is clearly closer to the first unseen cell of the rover's plan; None if
        there is none."""
        heli, cell_m = self.heli, self.truth.terrain.cell_m
        unseen = next((cell for cell in plan if not belief.known[cell]), None)
        if unseen is None:
            return None
        gap = np.array(unseen) - np.array(heli.cell)
        distance = float(np.hypot(*gap))
        reach = self.heli_cfg["max_range_m"] / cell_m
        for share in (1.0, 0.75, 0.5, 0.25):  # as far towards it as a pad allows
            row, col = np.array(heli.cell) + gap * min(1.0, share * reach / distance)
            pad = pads.pad_near((round(row), round(col)))
            closer_by = distance - float(np.hypot(pad[0] - unseen[0], pad[1] - unseen[1]))
            if closer_by > self.heli_cfg["scan_radius_m"] / cell_m and can_fly(
                heli, [pad], cell_m, self.heli_cfg
            ):
                return pad
        return None
