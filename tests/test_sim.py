from marsscout.belief import Truth, make_prior
from marsscout.sim import run_mission
from marsscout.terrain import synthetic

PRIOR = {"block_m": 8.0, "correlated_sigma_m": 0.5, "correlation_m": 10.0, "cell_sigma_m": 0.02,
         "uncertainty_mode": "uniform"}
TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}
MISSION = {"start_m": [5.0, 5.0], "goal_m": [50.0, 30.0], "sensor_radius_m": 3.0, "max_steps": 500}


def test_mission_counts_risk_events_and_reveals_the_path() -> None:
    terrain = synthetic(size=64, seed=0)
    truth = Truth.from_terrain(terrain, TRAV)
    truth.hazard[:] = False
    truth.hazard[20:23, :] = True  # a band the belief doesn't know about, so every route crosses it
    belief = make_prior(terrain, PRIOR, TRAV, seed=0)

    result = run_mission(truth, belief, MISSION)
    assert result.reached_goal
    assert result.risk_events >= 3
    assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in zip(result.path, result.path[1:]))
    assert all(belief.uncertainty[cell] == 0.0 for cell in result.path)


def test_mission_stops_at_max_steps() -> None:
    terrain = synthetic(size=64, seed=0)
    belief = make_prior(terrain, PRIOR, TRAV, seed=0)
    result = run_mission(Truth.from_terrain(terrain, TRAV), belief, {**MISSION, "max_steps": 10})
    assert result.steps == 10 and not result.reached_goal
