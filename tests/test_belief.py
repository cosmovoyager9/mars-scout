import inspect

import numpy as np

from marsscout.belief import Belief, CostBias, Truth, block_means, make_prior, prior_error_rates, prior_from_config, reveal, upsample
from marsscout.terrain import Terrain, synthetic
from marsscout.traversability import roughness_m, traversability_maps

PRIOR = {"block_m": 8.0, "smooth_m": 8.0, "correlated_sigma_m": 0.5, "correlation_m": 10.0, "block_sigma_m": 0.02,
         "uncertainty_mode": "terrain_aware"}
TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}


def test_block_averaging_keeps_a_plane_and_flattens_a_rock() -> None:
    row, col = np.mgrid[0:40, 0:40].astype(float)
    plane = 0.2 * row - 0.1 * col
    assert np.allclose(upsample(block_means(plane, 8), 8, plane.shape)[4:-4, 4:-4], plane[4:-4, 4:-4])

    rock = np.zeros((40, 40))
    rock[20, 20] = 1.0
    assert upsample(block_means(rock, 8), 8, rock.shape).max() < 0.05


def test_prior_noise_adds_no_fake_roughness() -> None:
    flat = Terrain(np.zeros((80, 80)), 1.0)
    prior = make_prior(flat, {**PRIOR, "correlated_sigma_m": 0.0, "block_sigma_m": 0.05}, TRAV, seed=0)
    assert np.ptp(prior.terrain.height) > 0.05  # the noise is there
    assert roughness_m(prior.terrain.height).max() < 0.02  # but it varies over blocks, not between neighbours


def test_prior_is_route_blind_and_seeded() -> None:
    assert list(inspect.signature(make_prior).parameters) == ["truth", "prior_cfg", "trav_cfg", "seed"]
    truth = synthetic(size=64, seed=0)
    a, b, c = (make_prior(truth, PRIOR, TRAV, seed) for seed in (1, 1, 2))
    assert np.array_equal(a.terrain.height, b.terrain.height)
    assert not np.array_equal(a.terrain.height, c.terrain.height)
    assert ((a.uncertainty >= 0.5) & (a.uncertainty <= 1.0)).all()


def test_ctx_prior_is_read_from_its_file_whatever_the_seed(tmp_path) -> None:
    truth = synthetic(size=64, seed=0)
    np.savez(tmp_path / "ctx.npz", height=np.zeros((64, 64)), cell_x_m=1.0, cell_y_m=1.0)
    cfg = {**PRIOR, "source": "ctx", "ctx_file": tmp_path / "ctx.npz"}
    a, b = (prior_from_config(truth, cfg, TRAV, seed) for seed in (1, 2))
    assert not a.terrain.height.any() and np.array_equal(a.cost, b.cost)
    assert not np.array_equal(prior_from_config(truth, {**PRIOR, "source": "simulated"}, TRAV, 1).cost, a.cost)


def test_reveal_copies_the_truth_inside_the_radius_only() -> None:
    terrain = synthetic(size=64, seed=3)
    truth = Truth.from_terrain(terrain, TRAV)
    belief = make_prior(terrain, PRIOR, TRAV, seed=0)
    before = belief.cost.copy()
    reveal(belief, truth, center=(5, 30), radius_cells=6.0)

    inside, outside = (5, 36), (5, 37)
    assert belief.uncertainty[inside] == 0.0 and belief.uncertainty[outside] > 0.0
    assert belief.terrain.height[inside] == terrain.height[inside]
    assert belief.cost[inside] == truth.cost[inside] and belief.hazard[inside] == truth.hazard[inside]
    assert belief.cost[outside] == before[outside]


def test_reveal_leaves_no_seam() -> None:
    # Regression: recomputing hazards on mixed truth/prior heights turned the edge of the
    # seen area into a fake cliff. Here the prior is flat ground believed 3 m too high.
    truth = Truth.from_terrain(Terrain(np.zeros((60, 60)), 1.0), TRAV)
    prior_terrain = Terrain(np.full((60, 60), 3.0), 1.0)
    belief = Belief(prior_terrain, np.ones((60, 60)), *traversability_maps(prior_terrain, **TRAV))
    reveal(belief, truth, center=(30, 30), radius_cells=10.0)
    assert not belief.hazard.any()


def test_error_rates() -> None:
    truth = np.array([True, True, False, False])
    prior = np.array([True, False, True, False])
    rates = prior_error_rates(prior, truth)
    assert rates["missed_rate"] == 0.5 and rates["false_rate"] == 0.5


def test_cost_bias_ignores_hazards_and_leaves_seen_cells_alone() -> None:
    shape = (20, 20)
    truth = Truth(Terrain(np.zeros(shape), 1.0), np.full(shape, 1.4), np.zeros(shape, dtype=bool))
    truth.cost[5, 5], truth.hazard[5, 5] = np.inf, True
    belief = Belief(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.ones(shape), np.zeros(shape, dtype=bool))
    belief.cost[15, 15] = np.inf  # a hazard the prior believes in, far from what is seen
    bias = CostBias(belief)
    bias.observe(belief, reveal(belief, truth, center=(5, 5), radius_cells=3.0))
    bias.apply(belief)
    assert np.isclose(bias.applied, 0.4)
    assert np.isclose(belief.cost[0, 19], 1.4) and belief.cost[5, 6] == 1.4 and np.isinf(belief.cost[5, 5]) and np.isinf(belief.cost[15, 15])
