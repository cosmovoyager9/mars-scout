import inspect

import numpy as np

from marsscout.belief import Belief, CostBias, Truth, block, block_means, make_prior, prior_error_rates, prior_from_config, reveal, unchecked, upsample
from marsscout.terrain import Terrain, synthetic
from marsscout.traversability import roughness_m, traversability_maps

PRIOR = {"block_m": 8.0, "smooth_m": 8.0, "correlated_sigma_m": 0.5, "correlation_m": 10.0, "block_sigma_m": 0.02,
         "uncertainty_mode": "terrain_aware"}
TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}
FOOT = {"half_width_m": 1.35, "turning_radius_m": 1.9, "soft_cost": 1.0}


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
    assert list(inspect.signature(make_prior).parameters) == ["truth", "prior_cfg", "trav_cfg", "seed", "footprint_cfg"]  # no start, goal or route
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


def test_reveal_shows_heights_in_the_radius_and_cost_where_the_neighbours_are_seen_too() -> None:
    terrain = synthetic(size=64, seed=3)
    truth = Truth.from_terrain(terrain, TRAV, FOOT)
    belief = make_prior(terrain, PRIOR, TRAV, seed=0)
    before = belief.cost.copy()
    known, changed = reveal(belief, truth, center=(5, 30), radius_cells=6.0)

    assert belief.terrain.height[5, 36] == terrain.height[5, 36] and belief.seen[5, 36] and not belief.seen[5, 37]
    # Cost and hazard need the heights two cells around: known 3 cells from the centre, not 4 (the corner (7, 36) is out of sight).
    inside, outside = (5, 33), (5, 34)
    assert belief.uncertainty[inside] == 0.0 and belief.uncertainty[outside] > 0.0
    assert belief.cost[inside] == truth.ground[inside] and belief.hazard[inside] == truth.hazard[inside]
    assert belief.cost[outside] == before[outside]
    assert np.array_equal(np.sort(known), np.flatnonzero(belief.uncertainty == 0.0)) and np.isin(known, changed).all()
    # Looking again from two cells on fills in what the first look left open.
    reveal(belief, truth, center=(5, 32), radius_cells=6.0)
    assert belief.uncertainty[outside] == 0.0


def test_reveal_leaves_no_seam() -> None:
    # Regression: recomputing hazards on mixed truth/prior heights turned the edge of the
    # seen area into a fake cliff. Here the prior is flat ground believed 3 m too high.
    truth = Truth.from_terrain(Terrain(np.zeros((60, 60)), 1.0), TRAV, FOOT)
    prior_terrain = Terrain(np.full((60, 60), 3.0), 1.0)
    belief = Belief(prior_terrain, np.ones((60, 60)), *traversability_maps(prior_terrain, **TRAV), FOOT)
    reveal(belief, truth, center=(30, 30), radius_cells=10.0)
    assert not belief.hazard.any() and np.isfinite(belief.cost).all()


def flat(shape: tuple[int, int] = (60, 60), footprint: dict | None = None) -> tuple[Truth, Belief]:
    truth = Truth(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.zeros(shape, dtype=bool))
    return truth, Belief(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.ones(shape), np.zeros(shape, dtype=bool), footprint)


def test_the_mast_camera_does_not_see_ground_behind_a_ridge() -> None:
    truth, belief = flat()
    truth.terrain.height[:, 35] = 3.0  # a wall taller than the 2 m mast, 5 cells east of the rover
    reveal(belief, truth, center=(30, 30), radius_cells=10.0, eye_m=2.0)
    assert belief.seen[30, 34] and belief.seen[30, 35] and not belief.seen[30, 36:41].any()  # the wall's face, nothing beyond
    assert belief.seen[30, 20:31].all() and belief.seen[21, 30]  # open ground the other way
    reveal(belief, truth, center=(30, 30), radius_cells=10.0)  # a look from overhead sees it all
    assert belief.seen[30, 36:41].all()

    # Ground that drops away behind a crest is hidden too; from 2 m up, a gentle dip is not.
    truth, belief = flat()
    truth.terrain.height[:, 34:] = -2.0
    reveal(belief, truth, center=(30, 30), radius_cells=10.0, eye_m=2.0)
    assert not belief.seen[30, 34:36].any() and belief.seen[30, 36:41].all()  # the foot of the 2 m drop is hidden, ground further out is not


def test_hidden_ground_costs_more_for_planning_and_is_blocked_before_the_rover_drives_onto_it() -> None:
    truth, belief = flat()
    belief.hidden_cost = 3.0
    truth.terrain.height[:, 35] = 3.0  # a wall the mast camera cannot see past
    reveal(belief, truth, center=(30, 30), radius_cells=10.0, eye_m=2.0)
    assert belief.shadow[30, 36] and not belief.shadow[30, 45]  # hidden and in range; out of range is not a shadow
    # For planning, hidden ground in range costs more than flat ground but stays finite; out of range the prior stands.
    assert belief.cost[30, 36] == 3.0 and belief.cost[30, 34] == 3.0 and belief.cost[30, 33] == 1.0 and belief.cost[30, 45] == 1.0
    assert unchecked(belief, (30, 33)) == [(29, 34), (30, 34), (31, 34)]  # column 34 is seen, but its cost needs column 36
    assert unchecked(belief, (30, 32)) == [] and unchecked(belief, (30, 45)) == []  # checked ground; far ground

    changed = block(belief, unchecked(belief, (30, 33)))
    assert np.isinf(belief.cost[30, 34]) and np.isfinite(belief.cost[30, 33]) and 30 * 60 + 34 in changed
    reveal(belief, truth, center=(30, 38), radius_cells=6.0)  # seen from overhead: no longer blocked
    assert not belief.blocked.any() and not belief.shadow[30, 36] and belief.cost[30, 34] == 1.0


def test_a_newly_seen_hazard_makes_the_ground_around_it_no_go() -> None:
    truth, belief = flat(footprint=FOOT)
    truth.hazard[30, 35] = True
    truth = Truth(truth.terrain, truth.cost + belief.inflation_of(truth.hazard), truth.hazard, np.where(truth.hazard, np.inf, 1.0))
    assert np.isfinite(belief.cost).all()
    known, changed = reveal(belief, truth, center=(30, 30), radius_cells=10.0)
    assert belief.hazard[30, 35] and np.isinf(belief.cost[30, 34]) and np.isinf(belief.cost[31, 36])  # within the half-width
    assert 1.0 < belief.cost[30, 33] < 2.0 and belief.cost[30, 32] == 1.0  # the soft zone, then free ground
    assert np.array_equal(belief.cost[26:35, 30:40], truth.cost[26:35, 30:40])
    assert 30 * 60 + 33 in changed


def test_the_tracking_margin_is_no_go_for_planning_but_not_a_hazard_contact() -> None:
    height = np.zeros((21, 21))
    height[10, 10] = 2.0  # a rock: a hazard cell and its ring of steep and rough neighbours
    truth = Truth.from_terrain(Terrain(height, 1.0), TRAV, {**FOOT, "tracking_margin_m": 0.4})
    east = 10 + int(np.argmin(truth.hazard[10, 10:]))  # the first cell east of the hazard
    assert truth.contact[10, east] and np.isinf(truth.scoring[10, east])  # 0.5 m from the hazard's edge: under the body
    assert np.isinf(truth.cost[10, east + 1]) and not truth.contact[10, east + 1]  # 1.5 m: inside the margin, no-go for the planner ...
    assert np.isclose(truth.scoring[10, east + 1], truth.ground[10, east + 1] + 1.0)  # ... but a route driven there has a finite cost
    assert truth.cost[10, east + 2] == truth.scoring[10, east + 2] == truth.ground[10, east + 2]  # 2.5 m: free ground


def test_error_rates() -> None:
    truth = np.array([True, True, False, False])
    prior = np.array([True, False, True, False])
    rates = prior_error_rates(prior, truth)
    assert rates["missed_rate"] == 0.5 and rates["false_rate"] == 0.5


def test_cost_bias_ignores_hazards_and_leaves_seen_cells_alone() -> None:
    shape = (20, 20)
    cost, hazard = np.full(shape, 1.4), np.zeros(shape, dtype=bool)
    cost[5, 5], hazard[5, 5] = np.inf, True
    truth = Truth(Terrain(np.zeros(shape), 1.0), cost, hazard)
    believed = np.ones(shape)
    believed[15, 15] = np.inf  # a hazard the prior believes in, far from what is seen
    belief = Belief(Terrain(np.zeros(shape), 1.0), np.ones(shape), believed, np.zeros(shape, dtype=bool))
    bias = CostBias(belief)
    bias.observe(belief, reveal(belief, truth, center=(5, 5), radius_cells=5.0)[0])
    bias.apply(belief)
    assert np.isclose(bias.applied, 0.4)
    assert np.isclose(belief.cost[0, 19], 1.4) and belief.cost[5, 6] == 1.4 and np.isinf(belief.cost[5, 5]) and np.isinf(belief.cost[15, 15])
