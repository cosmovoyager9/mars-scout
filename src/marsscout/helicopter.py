"""Helicopter: a battery that limits each flight, and the rule for where it may land.

Kinematic model: a flight is a chain of straight legs at constant speed, plus a fixed
time for take-off and landing. The battery is counted in seconds of flight; it refills
while the rover drives (one full charge per `recharge_steps` rover steps, standing in
for NASA's "one 90-second flight per Martian day").

Landing: a pad is a cell whose whole surroundings (within `pad_radius_m`) are gentle and
smooth enough in the truth. The helicopter may only land on pads the team has already
seen up close (by the rover, or by its own scans on this or an earlier flight), so it
never lands on ground it only knows from the orbital prior.

Scanning: while flying, the downward camera reveals a swath of half-width `scan_radius_m`
along the flight path.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.ndimage import binary_erosion

from marsscout.belief import Belief, Truth, reveal_along
from marsscout.planners import Cell
from marsscout.traversability import slope_deg, step_height_m


@dataclass
class Helicopter:
    cell: Cell
    battery_s: float
    flights: int = 0
    flown_m: float = 0.0


def disk(radius_cells: float) -> np.ndarray:
    reach = int(radius_cells)
    rr, cc = np.mgrid[-reach : reach + 1, -reach : reach + 1]
    return rr**2 + cc**2 <= radius_cells**2


def safe_pads(truth: Truth, heli_cfg: dict[str, Any]) -> np.ndarray:
    """True where a landing is safe in the truth: every cell within the pad radius is under the landing limits."""
    height, cell_m = truth.terrain.height, truth.terrain.cell_m
    gentle = (slope_deg(height, cell_m) <= heli_cfg["max_landing_slope_deg"]) & (step_height_m(height) <= heli_cfg["max_landing_step_m"])
    return binary_erosion(gentle & ~truth.hazard, disk(heli_cfg["pad_radius_m"] / cell_m))


def known_pads(pads: np.ndarray, belief: Belief, heli_cfg: dict[str, Any]) -> np.ndarray:
    """Safe pads whose whole surroundings have been seen up close (uncertainty 0)."""
    seen = binary_erosion(belief.uncertainty == 0.0, disk(heli_cfg["pad_radius_m"] / belief.terrain.cell_m))
    return pads & seen


def route_length_m(route: list[Cell], cell_m: float) -> float:
    return cell_m * sum(math.dist(a, b) for a, b in zip(route, route[1:]))


def flight_time_s(distance_m: float, heli_cfg: dict[str, Any]) -> float:
    return heli_cfg["takeoff_landing_s"] + distance_m / heli_cfg["speed_m_s"]


def can_fly(heli: Helicopter, waypoints: list[Cell], cell_m: float, heli_cfg: dict[str, Any]) -> bool:
    """Can it fly from where it stands through the waypoints, within range and battery?"""
    distance_m = route_length_m([heli.cell, *waypoints], cell_m)
    return distance_m <= heli_cfg["max_range_m"] and flight_time_s(distance_m, heli_cfg) <= heli.battery_s


def fly(heli: Helicopter, waypoints: list[Cell], cell_m: float, heli_cfg: dict[str, Any]) -> None:
    """Fly through the waypoints and land on the last one."""
    distance_m = route_length_m([heli.cell, *waypoints], cell_m)
    heli.battery_s -= flight_time_s(distance_m, heli_cfg)
    heli.flown_m += distance_m
    heli.flights += 1
    heli.cell = waypoints[-1]


def scan(heli: Helicopter, waypoints: list[Cell], belief: Belief, truth: Truth, heli_cfg: dict[str, Any]) -> np.ndarray:
    """Reveal the ground under the flight from where it stands through the waypoints; return the changed cells."""
    return reveal_along(belief, truth, [heli.cell, *waypoints], heli_cfg["scan_radius_m"] / truth.terrain.cell_m)


def recharge(heli: Helicopter, heli_cfg: dict[str, Any]) -> None:
    """One rover step of charging."""
    heli.battery_s = min(heli_cfg["max_flight_s"], heli.battery_s + heli_cfg["max_flight_s"] / heli_cfg["recharge_steps"])
