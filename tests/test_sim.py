import math

import numpy as np
import pytest

from marsscout.belief import Belief, Truth
from marsscout.planners import path_cost
from marsscout.sim import MissionResult, run_mission
from marsscout.terrain import Terrain

MISSION = {"start_m": [5.0, 5.0], "goal_m": [50.0, 30.0], "sensor_radius_m": 3.0, "max_steps": 500,
           "planner": "astar", "replan_cost_rise": 0.0,
           "unseen_cost": "prior", "bias_tolerance": 0.01}
HELI = {"max_flight_s": 90.0, "max_range_m": 40.0, "speed_m_s": 5.0, "takeoff_landing_s": 20.0, "recharge_steps": 10,
        "max_landing_slope_deg": 10.0, "max_landing_step_m": 0.13, "pad_radius_m": 2.0, "scan_radius_m": 4.0}


def config(strategy: str = "none", **mission: object) -> dict:
    return {"mission": {**MISSION, **mission}, "helicopter": HELI,
            "scouting": {"strategy": strategy, "lookahead_m": 20.0, "candidate_spacing_m": 5.0}}


def flat_world(wall_cols: slice) -> tuple[Truth, Belief]:
    """Flat ground with a hazard wall along row 20 that the belief doesn't know about."""
    shape = (64, 64)
    truth = Truth(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.zeros(shape, dtype=bool))
    truth.hazard[20, wall_cols] = True
    truth.cost[20, wall_cols] = np.inf
    belief = Belief(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.ones(shape), np.zeros(shape, dtype=bool))
    return truth, belief


@pytest.mark.parametrize("planner", ["astar", "dstar_lite"])
def test_rover_replans_around_a_wall_it_did_not_know(planner: str) -> None:
    truth, belief = flat_world(slice(0, 40))
    result = run_mission(truth, belief, config(planner=planner))
    assert result.reached_goal and result.risk_events == 0 and result.replans >= 1
    assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in zip(result.path, result.path[1:]))
    assert all(belief.uncertainty[cell] == 0.0 for cell in result.path)


def test_rover_stops_when_no_route_is_left() -> None:
    truth, belief = flat_world(slice(None))
    result = run_mission(truth, belief, config())
    assert not result.reached_goal and result.risk_events == 0


def test_costlier_ground_triggers_a_replan_only_above_the_tolerance() -> None:
    def replans(tolerance: float) -> int:
        truth, belief = flat_world(slice(0, 0))
        truth.cost[20:30, :] = 1.5  # 10 rows the belief thinks are cheaper; no way around
        return run_mission(truth, belief, config(replan_cost_rise=tolerance)).replans

    assert replans(0.0) >= 1
    assert replans(100.0) == 0


def test_mission_stops_at_max_steps() -> None:
    truth, belief = flat_world(slice(0, 0))
    result = run_mission(truth, belief, config(max_steps=10))
    assert result.steps == 10 and not result.reached_goal


def pocket_world() -> tuple[Truth, Belief]:
    """Flat ground with a U-shaped wall, open to the north, between start and goal; the belief doesn't know it."""
    truth, belief = flat_world(slice(0, 0))
    truth.hazard[30, 10:41] = truth.hazard[15:31, 10] = truth.hazard[15:31, 40] = True
    truth.cost[truth.hazard] = np.inf
    return truth, belief


def pocket_mission(strategy: str) -> tuple[Truth, MissionResult]:
    truth, belief = pocket_world()
    cfg = config(strategy, planner="dstar_lite", replan_cost_rise=-np.inf, start_m=[5.0, 25.0], goal_m=[55.0, 25.0])
    return truth, run_mission(truth, belief, cfg)


@pytest.mark.parametrize("strategy", ["fixed_lookahead", "uncertainty_driven"])
def test_scouting_flights_stay_within_the_rules(strategy: str) -> None:
    truth, result = pocket_mission(strategy)
    assert result.reached_goal and result.risk_events == 0 and len(result.flights) >= 2
    hazard_rows, hazard_cols = np.nonzero(truth.hazard)
    for takeoff, target, landing in result.flights:
        assert math.dist(takeoff, target) + math.dist(target, landing) <= HELI["max_range_m"]
        assert np.hypot(hazard_rows - landing[0], hazard_cols - landing[1]).min() > HELI["pad_radius_m"]
    assert all(a[2] == b[0] for a, b in zip(result.flights, result.flights[1:]))  # takes off where it landed


@pytest.mark.parametrize("strategy", ["fixed_lookahead", "uncertainty_driven"])
def test_scouting_keeps_the_rover_out_of_a_dead_end(strategy: str) -> None:
    truth, alone = pocket_mission("none")
    _, scouted = pocket_mission(strategy)
    assert path_cost(truth.cost, scouted.path) < 0.8 * path_cost(truth.cost, alone.path)


def test_bias_correction_learns_that_unseen_ground_costs_more_than_the_prior_says() -> None:
    truth, belief = flat_world(slice(0, 0))
    truth.cost[:] = 1.5  # the belief says 1.0 everywhere
    result = run_mission(truth, belief, config(unseen_cost="bias_corrected", max_steps=5))
    assert result.bias_updates == 1  # the first look is enough; later looks agree with it
    assert np.allclose(belief.cost, 1.5)
