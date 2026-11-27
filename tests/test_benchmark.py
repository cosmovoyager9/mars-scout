import math

import numpy as np
from worlds import blank_belief, truth_of

from marsscout.belief import Truth
from marsscout.benchmark import fresh_copy, load_pairs, sample_pairs
from marsscout.planners import astar

BENCH = {
    "pairs_seed": 1,
    "pairs": 20,
    "min_distance_m": 30.0,
    "max_distance_m": 45.0,
    "clear_radius_m": 3.0,
    "exclude_boxes": [[0, 20, 0, 20]],
}


def walled_truth() -> Truth:
    """Flat ground with a wall with one gap, and a walled-off corner no route can leave."""
    hazard = np.zeros((64, 64), dtype=bool)
    hazard[32, 5:] = True
    hazard[50, 50:] = hazard[50:, 50] = True
    return truth_of(hazard)


def test_pairs_follow_the_rules_and_repeat_for_a_seed() -> None:
    truth = walled_truth()
    pairs = sample_pairs(truth, BENCH)
    assert len(pairs) == 20 and pairs == sample_pairs(truth, BENCH)
    assert pairs != sample_pairs(truth, {**BENCH, "pairs_seed": 2})
    hazard_rows, hazard_cols = np.nonzero(truth.hazard)
    for start, goal in pairs:
        assert 30.0 <= math.dist(start, goal) <= 45.0
        assert astar(truth.cost, start, goal)  # a route exists
        for row, col in (start, goal):
            assert np.hypot(hazard_rows - row, hazard_cols - col).min() > 3.0
            assert not (row < 20 and col < 20) and not (row > 50 and col > 50)


def test_fresh_copy_shares_no_map_with_the_prior() -> None:
    prior = blank_belief((4, 4))
    copy = fresh_copy(prior)
    copy.cost[:] = copy.ground[:] = 9.0
    copy.hazard[:] = copy.known[:] = copy.seen[:] = True
    assert (prior.cost == 1.0).all() and (prior.ground == 1.0).all()
    assert not prior.hazard.any() and not prior.known.any() and not prior.seen.any()


def test_the_kept_pairs_are_the_fifty_first_drawn() -> None:
    for patch in ("landing", "rough", "rugged"):
        pairs = load_pairs(f"configs/pairs/{patch}.csv")
        assert len(pairs) == 50 and all(1000.0 <= math.dist(start, goal) <= 1500.0 for start, goal in pairs)
