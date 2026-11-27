import math

import numpy as np
import pytest

from marsscout.belief import Belief, Truth
from marsscout.planners import track_cost
from marsscout.sim import Mission, MissionResult, run_mission
from marsscout.terrain import Terrain
from marsscout.traversability import inflation

MISSION = {"start_m": [5.0, 5.0], "goal_m": [50.0, 30.0], "sensor_radius_m": 5.0, "mast_height_m": 2.0, "shortcut_reach_m": 30.0, "hidden_cost": 3.0, "max_steps": 500,
           "planner": "astar", "replan_cost_rise": 0.0,
           "unseen_cost": "prior", "bias_tolerance": 0.01}
HELI = {"max_flight_s": 90.0, "max_range_m": 40.0, "speed_m_s": 5.0, "takeoff_landing_s": 20.0, "recharge_steps": 10,
        "max_landing_slope_deg": 10.0, "max_landing_step_m": 0.13, "pad_radius_m": 2.0, "scan_radius_m": 7.0}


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
    assert all(math.dist(a, b) <= 1.0 + 1e-9 for a, b in zip(result.track, result.track[1:]))  # one cell's length per step
    assert all(belief.uncertainty[cell] == 0.0 for cell in result.path)
    # Straight lines, not a staircase: at most a tenth longer than the two straight legs around the wall's end.
    length = sum(math.dist(a, b) for a, b in zip(result.track, result.track[1:]))
    assert length < 1.1 * (math.dist((5, 5), (20, 40)) + math.dist((20, 40), (50, 30)))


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
    assert track_cost(truth.cost, np.array(scouted.track)) < 0.8 * track_cost(truth.cost, np.array(alone.track))


def test_bias_correction_learns_that_unseen_ground_costs_more_than_the_prior_says() -> None:
    truth, belief = flat_world(slice(0, 0))
    truth.cost[:] = 1.5  # the belief says 1.0 everywhere
    result = run_mission(truth, belief, config(unseen_cost="bias_corrected", max_steps=5))
    assert result.bias_updates == 1  # the first look is enough; later looks agree with it
    assert np.allclose(belief.cost, 1.5)


def test_rover_backs_out_when_a_hazard_turns_up_right_beside_it() -> None:
    # A hazard hidden in a 2 m dip: the mast camera sees into it only from the rim, when the rover's body is already too close.
    shape = (40, 40)
    height = np.zeros(shape)
    height[18:23, 18:23] = -2.0
    hazard = np.zeros(shape, dtype=bool)
    hazard[20, 20] = True
    foot = {"half_width_m": 1.35, "turning_radius_m": 1.9, "soft_cost": 1.0}
    truth = Truth(Terrain(height, 1.0), 1.0 + inflation(hazard, 1.0, **foot), hazard, np.where(hazard, np.inf, 1.0))
    belief = Belief(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.ones(shape), np.zeros(shape, dtype=bool), foot)
    result = run_mission(truth, belief, config(planner="dstar_lite", replan_cost_rise=-np.inf, start_m=[20.0, 5.0], goal_m=[20.0, 35.0], sensor_radius_m=8.0))
    assert result.reached_goal and result.risk_events == 0
    assert min(math.dist(point, (20, 20)) for point in result.track) >= 1.85  # never closer than its half-width to the hazard's edge


def test_a_rover_carried_onto_known_no_go_ground_gives_up_that_passage_and_in_the_end_the_mission() -> None:
    # A wall with one gap, known from the start. Something (a real controller's drift) keeps putting the rover on the no-go
    # ground beside the gap: it must not try the same passage for ever.
    shape = (40, 40)
    cost, hazard = np.ones(shape), np.zeros(shape, dtype=bool)
    hazard[20, :18] = hazard[20, 23:] = True
    cost[hazard] = np.inf
    truth = Truth(Terrain(np.zeros(shape), 1.0), cost, hazard)
    belief = Belief(Terrain(np.zeros(shape), 1.0), np.zeros(shape), cost.copy(), hazard.copy())
    mission = Mission(truth, belief, config(planner="dstar_lite", replan_cost_rise=-np.inf, start_m=[10.0, 20.0], goal_m=[30.0, 20.0]))
    for _ in range(9):
        assert mission.think()
        mission.move_to(mission.next_position())
    assert mission.cell == (19, 20)
    mission.move_to((20.0, 22.6))  # carried sideways onto the wall beside the gap
    assert mission.think() and mission.result.strays == 1 and mission.retreat is not None  # it backs out ...
    assert not np.isfinite(belief.cost[20, 21]) and not np.isfinite(belief.cost[20, 22])  # ... and gives up that side of the gap
    mission.move_to(mission.next_position())
    assert mission.think() and (20, 21) not in mission.plan and (20, 22) not in mission.plan  # the next route keeps away from it

    # Carried off again and again, it stops and the mission fails instead of trying for ever.
    for strays in range(2, 12):
        mission.move_to((20.0, 16.0))
        if not mission.think():
            break
        mission.move_to(mission.next_position())
        mission.think()
    assert strays == 6 and not mission.result.reached_goal
