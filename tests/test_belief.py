import inspect

import numpy as np

from marsscout.belief import block_average, make_prior, prior_error_rates, reveal
from marsscout.terrain import Terrain, synthetic
from marsscout.traversability import traversability_maps

PRIOR = {"block_m": 8.0, "correlated_sigma_m": 0.5, "correlation_m": 10.0, "cell_sigma_m": 0.02,
         "uncertainty_mode": "terrain_aware"}
TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}


def test_block_average_keeps_a_plane_and_flattens_a_rock() -> None:
    row, col = np.mgrid[0:40, 0:40].astype(float)
    plane = 0.2 * row - 0.1 * col
    assert np.allclose(block_average(plane, 8)[4:-4, 4:-4], plane[4:-4, 4:-4])

    rock = np.zeros((40, 40))
    rock[20, 20] = 1.0
    assert block_average(rock, 8).max() < 0.05


def test_prior_is_route_blind_and_seeded() -> None:
    assert list(inspect.signature(make_prior).parameters) == ["truth", "prior_cfg", "trav_cfg", "seed"]
    truth = synthetic(size=64, seed=0)
    a, b, c = (make_prior(truth, PRIOR, TRAV, seed) for seed in (1, 1, 2))
    assert np.array_equal(a.terrain.height, b.terrain.height)
    assert not np.array_equal(a.terrain.height, c.terrain.height)
    assert ((a.uncertainty >= 0.5) & (a.uncertainty <= 1.0)).all()


def test_reveal_matches_a_full_recompute() -> None:
    truth = synthetic(size=64, seed=3)
    belief = make_prior(truth, PRIOR, TRAV, seed=0)
    reveal(belief, truth, center=(5, 30), radius_cells=6.0, trav_cfg=TRAV)

    assert belief.uncertainty[5, 30] == 0.0 and belief.uncertainty[5, 37] > 0.0
    assert belief.terrain.height[5, 30] == truth.height[5, 30]
    cost, hazard = traversability_maps(Terrain(belief.terrain.height, truth.cell_m), **TRAV)
    assert np.array_equal(hazard, belief.hazard)
    assert np.allclose(cost, belief.cost)


def test_error_rates() -> None:
    truth = np.array([True, True, False, False])
    prior = np.array([True, False, True, False])
    rates = prior_error_rates(prior, truth)
    assert rates["missed_rate"] == 0.5 and rates["false_rate"] == 0.5
