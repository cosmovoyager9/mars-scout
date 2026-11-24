import numpy as np
import pytest

from marsscout.belief import Belief, Truth
from marsscout.sim import run_mission
from marsscout.terrain import Terrain

MISSION = {"start_m": [5.0, 5.0], "goal_m": [50.0, 30.0], "sensor_radius_m": 3.0, "max_steps": 500,
           "planner": "astar", "replan_cost_rise": 0.0}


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
    result = run_mission(truth, belief, {**MISSION, "planner": planner})
    assert result.reached_goal and result.risk_events == 0 and result.replans >= 1
    assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in zip(result.path, result.path[1:]))
    assert all(belief.uncertainty[cell] == 0.0 for cell in result.path)


def test_rover_stops_when_no_route_is_left() -> None:
    truth, belief = flat_world(slice(None))
    result = run_mission(truth, belief, MISSION)
    assert not result.reached_goal and result.risk_events == 0


def test_costlier_ground_triggers_a_replan_only_above_the_tolerance() -> None:
    def replans(tolerance: float) -> int:
        truth, belief = flat_world(slice(0, 0))
        truth.cost[20:30, :] = 1.5  # 10 rows the belief thinks are cheaper; no way around
        return run_mission(truth, belief, {**MISSION, "replan_cost_rise": tolerance}).replans

    assert replans(0.0) >= 1
    assert replans(100.0) == 0


def test_mission_stops_at_max_steps() -> None:
    truth, belief = flat_world(slice(0, 0))
    result = run_mission(truth, belief, {**MISSION, "max_steps": 10})
    assert result.steps == 10 and not result.reached_goal
