import numpy as np

from marsscout.belief import Truth
from marsscout.metrics import exposure_m, mission_metrics, paired_bootstrap
from marsscout.terrain import Terrain
from marsscout.traversability import inflation, limit_ratio

TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}


def test_limit_ratio_is_one_at_the_slope_limit() -> None:
    ramp = Terrain(np.tan(np.radians(30.0)) * np.arange(20.0)[None, :].repeat(20, axis=0), 1.0)
    assert np.allclose(limit_ratio(ramp, **TRAV)[5:-5, 5:-5], 1.0)


def test_exposure_counts_only_near_limit_ground_that_is_not_a_hazard() -> None:
    ratio = np.array([[0.1, 0.7, 0.9, 1.2, 0.5]])
    path = [(0, 0), (0, 1), (0, 2), (0, 3), (0, 4)]
    assert exposure_m(ratio, path, 2 / 3, cell_m=2.0) == 4.0  # the 0.7 and 0.9 cells; 1.2 is a hazard, not exposure
    assert exposure_m(ratio, path, 5 / 6, cell_m=2.0) == 2.0
    assert exposure_m(ratio, [(0, 0)], 2 / 3, cell_m=2.0) == 0.0
    assert np.isclose(exposure_m(ratio, [(0, 0), (0.2, 0.6), (0.4, 1.2)], 2 / 3, cell_m=1.0), 2 * np.hypot(0.2, 0.6))  # off the cell centres


def test_mission_metrics_against_the_best_route() -> None:
    truth = Truth(Terrain(np.zeros((5, 5)), 1.0), np.ones((5, 5)), np.zeros((5, 5), dtype=bool))
    detour = [(0, 0), (1, 1), (0, 2), (0, 3)]  # best is straight along row 0: cost 3, 3 m
    metrics = mission_metrics(truth, np.zeros((5, 5)), detour, (0, 3), 3.0, 3.0, exclude_boxes=[[1, 2, 0, 5]])
    assert not metrics["failed"] and metrics["hazard_entries"] == 0 and metrics["in_excluded_box"]
    assert np.isclose(metrics["wasted_cost"], (1 + 2 * np.sqrt(2)) / 3 - 1) and np.isclose(metrics["wasted_length"], metrics["wasted_cost"])

    stopped = mission_metrics(truth, np.zeros((5, 5)), detour[:2], (0, 3), 3.0, 3.0, exclude_boxes=[])
    assert stopped["failed"] and np.isnan(stopped["wasted_cost"]) and not stopped["in_excluded_box"]


def test_a_hazard_under_the_body_counts_even_when_the_centre_misses_it() -> None:
    hazard = np.zeros((7, 7), dtype=bool)
    hazard[3, 3] = True
    terrain = Terrain(np.zeros((7, 7)), 1.0)
    truth = Truth(terrain, 1.0 + inflation(hazard, 1.0, half_width_m=1.35, turning_radius_m=1.9, soft_cost=0.0), hazard)
    beside = mission_metrics(truth, np.zeros((7, 7)), [(2, 0), (2, 1), (2, 2), (2, 3), (2, 4), (2, 5)], (2, 5), 5.0, 5.0, exclude_boxes=[])
    assert beside["hazard_entries"] == 3 and beside["centre_hazard_entries"] == 0 and np.isinf(beside["true_cost"])
    clear = mission_metrics(truth, np.zeros((7, 7)), [(1, 0), (1, 3), (1, 6)], (1, 6), 6.0, 6.0, exclude_boxes=[])
    assert clear["hazard_entries"] == 0 and np.isclose(clear["true_cost"], 6.0)


def test_paired_bootstrap_interval_brackets_the_mean_and_repeats() -> None:
    differences = np.random.default_rng(0).normal(-1.0, 1.0, size=50)
    mean, low, high = paired_bootstrap(differences)
    assert low < mean < high < 0.0 and np.isclose(mean, differences.mean())
    assert paired_bootstrap(differences) == (mean, low, high)
    assert paired_bootstrap(np.full(10, 2.0)) == (2.0, 2.0, 2.0)
