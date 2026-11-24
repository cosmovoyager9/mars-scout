import numpy as np

from marsscout.belief import Truth
from marsscout.metrics import exposure_m, mission_metrics, paired_bootstrap
from marsscout.terrain import Terrain
from marsscout.traversability import limit_ratio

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


def test_mission_metrics_against_the_best_route() -> None:
    truth = Truth(Terrain(np.zeros((5, 5)), 1.0), np.ones((5, 5)), np.zeros((5, 5), dtype=bool))
    detour = [(0, 0), (1, 1), (0, 2), (0, 3)]  # best is straight along row 0: cost 3, 3 m
    metrics = mission_metrics(truth, np.zeros((5, 5)), detour, (0, 3), 3.0, 3.0, exclude_boxes=[[1, 2, 0, 5]])
    assert not metrics["failed"] and metrics["hazard_entries"] == 0 and metrics["in_excluded_box"]
    assert np.isclose(metrics["wasted_cost"], (1 + 2 * np.sqrt(2)) / 3 - 1) and np.isclose(metrics["wasted_length"], metrics["wasted_cost"])

    stopped = mission_metrics(truth, np.zeros((5, 5)), detour[:2], (0, 3), 3.0, 3.0, exclude_boxes=[])
    assert stopped["failed"] and np.isnan(stopped["wasted_cost"]) and not stopped["in_excluded_box"]


def test_paired_bootstrap_interval_brackets_the_mean_and_repeats() -> None:
    differences = np.random.default_rng(0).normal(-1.0, 1.0, size=50)
    mean, low, high = paired_bootstrap(differences)
    assert low < mean < high < 0.0 and np.isclose(mean, differences.mean())
    assert paired_bootstrap(differences) == (mean, low, high)
    assert paired_bootstrap(np.full(10, 2.0)) == (2.0, 2.0, 2.0)
