"""Small hand-made worlds for the tests."""

import numpy as np

from marsscout.belief import Belief, Truth
from marsscout.terrain import Terrain
from marsscout.traversability import clearance_m, inflation

ROVER = {"half_width_m": 1.35, "turning_radius_m": 1.9, "soft_cost": 1.0, "safety_margin_m": 0.4}
# A rover with no width to speak of: only the hazard cells themselves are no-go.
POINT = {"half_width_m": 0.4, "turning_radius_m": 0.45, "soft_cost": 0.0, "safety_margin_m": 0.0}


def truth_of(
    hazard: np.ndarray,
    ground: float | np.ndarray = 1.0,
    footprint: dict = POINT,
    height: np.ndarray | None = None,
) -> Truth:
    """A true map with the given hazard cells on ground of the given cost."""
    terrain = Terrain(np.zeros(hazard.shape) if height is None else height, 1.0)
    ground = np.where(hazard, np.inf, ground)
    contact = clearance_m(hazard, 1.0) < footprint["half_width_m"]
    return Truth(terrain, ground + inflation(hazard, 1.0, **footprint), hazard, ground, contact)


def blank_belief(shape: tuple[int, int], footprint: dict = POINT) -> Belief:
    """A belief that expects flat, free ground of cost 1 everywhere."""
    return Belief(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.zeros(shape, dtype=bool), footprint)
