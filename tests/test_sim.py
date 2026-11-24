import numpy as np

from marsscout.belief import make_prior
from marsscout.sim import run_mission, straight_line
from marsscout.terrain import synthetic

PRIOR = {"block_m": 8.0, "correlated_sigma_m": 0.5, "correlation_m": 10.0, "cell_sigma_m": 0.02,
         "uncertainty_mode": "uniform"}
TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}
MISSION = {"start_m": [5.0, 5.0], "goal_m": [50.0, 30.0], "sensor_radius_m": 3.0, "max_steps": 500}


def test_straight_line_moves_one_cell_at_a_time() -> None:
    line = straight_line(None, (0, 0), (7, 3))
    assert line[0] == (0, 0) and line[-1] == (7, 3)
    assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in zip(line, line[1:]))


def test_mission_counts_risk_events_and_reveals_the_path() -> None:
    truth = synthetic(size=64, seed=0)
    hazard = np.zeros(truth.shape, dtype=bool)
    hazard[20:23, :] = True  # a band the straight line must cross
    belief = make_prior(truth, PRIOR, TRAV, seed=0)

    result = run_mission(truth, hazard, belief, MISSION, TRAV)
    assert result.reached_goal
    assert result.steps == 45
    assert result.risk_events == 3
    assert all(belief.uncertainty[cell] == 0.0 for cell in result.path)


def test_mission_stops_at_max_steps() -> None:
    truth = synthetic(size=64, seed=0)
    belief = make_prior(truth, PRIOR, TRAV, seed=0)
    result = run_mission(truth, np.zeros(truth.shape, bool), belief, {**MISSION, "max_steps": 10}, TRAV)
    assert result.steps == 10 and not result.reached_goal
