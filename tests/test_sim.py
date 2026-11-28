import math

import numpy as np
import pytest
from worlds import ROVER, blank_belief, truth_of

from marsscout.belief import Truth, reveal_along
from marsscout.planners import track_cost
from marsscout.sim import Mission, MissionResult, run_mission

MISSION = {
    "start_m": [5.0, 5.0],
    "goal_m": [50.0, 30.0],
    "sensor_radius_m": 5.0,
    "mast_height_m": 2.0,
    "line_of_sight": True,
    "hidden_cost": 0.0,
    "shortcut_reach_m": 30.0,
    "max_steps": 500,
    "map_correction": "uncorrected",
    "correction_every_m": 50.0,
}
HELI = {
    "max_flight_s": 90.0,
    "max_range_m": 40.0,
    "speed_m_s": 5.0,
    "takeoff_landing_s": 20.0,
    "recharge_steps": 10,
    "max_landing_slope_deg": 10.0,
    "max_landing_step_m": 0.13,
    "pad_radius_m": 2.0,
    "radius_m": 0.6,
    "scan_radius_m": 7.0,
}
SHAPE = (64, 64)


def config(strategy: str = "none", **mission: object) -> dict:
    scouting = {"strategy": strategy, "lookahead_m": 20.0, "candidate_spacing_m": 5.0}
    return {"mission": {**MISSION, **mission}, "helicopter": HELI, "scouting": scouting}


def walled(wall_cols: slice) -> Truth:
    """Flat ground with a hazard wall along row 20."""
    hazard = np.zeros(SHAPE, dtype=bool)
    hazard[20, wall_cols] = True
    return truth_of(hazard)


def contacts(truth: Truth, result: MissionResult) -> int:
    return sum(bool(truth.contact[cell]) for cell in result.path[1:])


def test_rover_replans_around_a_wall_it_did_not_know() -> None:
    truth, belief = walled(slice(0, 40)), blank_belief(SHAPE)
    result = run_mission(truth, belief, config())
    track = result.track
    assert result.reached_goal and contacts(truth, result) == 0
    assert all(math.dist(a, b) <= 1.0 + 1e-9 for a, b in zip(track, track[1:]))  # one cell's length per step
    assert all(belief.known[cell] for cell in result.path)
    # Straight lines, not a staircase: at most a tenth longer than the two straight legs around the wall's
    # end.
    length = sum(math.dist(a, b) for a, b in zip(track, track[1:]))
    assert length < 1.1 * (math.dist((5, 5), (20, 40)) + math.dist((20, 40), (50, 30)))


def test_rover_stops_when_no_route_is_left() -> None:
    truth = walled(slice(None))
    result = run_mission(truth, blank_belief(SHAPE), config())
    assert not result.reached_goal and contacts(truth, result) == 0


def test_mission_stops_at_max_steps() -> None:
    result = run_mission(walled(slice(0, 0)), blank_belief(SHAPE), config(max_steps=10))
    assert result.steps == 10 and not result.reached_goal


def pocket_mission(strategy: str) -> tuple[Truth, MissionResult]:
    """Flat ground with a U-shaped wall, open to the north, between start and goal; the belief doesn't know
    it."""
    hazard = np.zeros(SHAPE, dtype=bool)
    hazard[30, 10:41] = hazard[15:31, 10] = hazard[15:31, 40] = True
    truth = truth_of(hazard)
    return truth, run_mission(
        truth, blank_belief(SHAPE), config(strategy, start_m=[5.0, 25.0], goal_m=[55.0, 25.0])
    )


@pytest.mark.parametrize("strategy", ["fixed_lookahead", "most_unseen"])
def test_scouting_flights_stay_within_the_rules(strategy: str) -> None:
    truth, result = pocket_mission(strategy)
    assert result.reached_goal and contacts(truth, result) == 0 and len(result.flights) >= 2
    hazard_rows, hazard_cols = np.nonzero(truth.hazard)
    for takeoff, target, landing in result.flights:
        assert math.dist(takeoff, target) + math.dist(target, landing) <= HELI["max_range_m"]
        assert np.hypot(hazard_rows - landing[0], hazard_cols - landing[1]).min() > HELI["pad_radius_m"]
    assert all(a[2] == b[0] for a, b in zip(result.flights, result.flights[1:]))  # takes off where it landed


@pytest.mark.parametrize("strategy", ["fixed_lookahead", "most_unseen"])
def test_scouting_keeps_the_rover_out_of_a_dead_end(strategy: str) -> None:
    truth, alone = pocket_mission("none")
    _, scouted = pocket_mission(strategy)
    assert track_cost(truth.ground, np.array(scouted.track)) < 0.8 * track_cost(
        truth.ground, np.array(alone.track)
    )


def test_map_correction_learns_that_unseen_ground_costs_more_than_the_orbital_map_says() -> None:
    truth, belief = (
        truth_of(np.zeros(SHAPE, dtype=bool), ground=1.5),
        blank_belief(SHAPE),
    )  # the belief says 1.0
    result = run_mission(
        truth, belief, config(map_correction="corrected", correction_every_m=4.0, max_steps=10)
    )
    assert result.bias_updates == 2  # after 4 and after 8 m
    assert np.allclose(belief.cost, 1.5)

    belief = blank_belief(SHAPE)
    late = run_mission(truth, belief, config(map_correction="corrected", max_steps=10))  # every 50 m: not yet
    assert late.bias_updates == 0 and belief.cost[40, 40] == 1.0

    belief = blank_belief(SHAPE)
    flown = run_mission(truth, belief, config("fixed_lookahead", map_correction="corrected", max_steps=3))
    assert (
        len(flown.flights) == 1 and flown.bias_updates == 1 and belief.cost[40, 40] == 1.5
    )  # a flight triggers it too


def test_rover_backs_out_when_a_hazard_turns_up_right_beside_it() -> None:
    # A hazard hidden in a 2 m dip: the mast camera sees into it only from the rim, when the rover's body is
    # already too close.
    shape = (40, 40)
    height = np.zeros(shape)
    height[18:23, 18:23] = -2.0
    hazard = np.zeros(shape, dtype=bool)
    hazard[20, 20] = True
    truth = truth_of(hazard, footprint=ROVER, height=height)
    mission = config(start_m=[20.0, 5.0], goal_m=[20.0, 35.0], sensor_radius_m=8.0)
    result = run_mission(truth, blank_belief(shape, ROVER), mission)
    assert result.reached_goal and contacts(truth, result) == 0
    assert (
        min(math.dist(point, (20, 20)) for point in result.track) >= 1.85
    )  # its half-width from the hazard's edge


def test_rover_backs_out_when_a_scan_shows_a_hazard_right_beside_it() -> None:
    # A hazard beside a trench the mast camera cannot see into: its neighbourhood is not all seen, so it
    # stays unknown until the helicopter scans it, with the rover already inside its no-go distance.
    shape = (40, 40)
    height = np.zeros(shape)
    height[:, 24] = -3.0
    hazard = np.zeros(shape, dtype=bool)
    hazard[21, 22] = True
    truth, belief = truth_of(hazard, footprint=ROVER, height=height), blank_belief(shape, ROVER)
    cfg = config("fixed_lookahead", start_m=[20.0, 19.0], goal_m=[20.0, 35.0], sensor_radius_m=8.0)
    mission = Mission(truth, belief, cfg)
    mission.scout.step = lambda *_: None  # no flight on the first step
    assert mission.think()
    mission.move_to(mission.next_position())
    mission.scout.step = lambda *_: reveal_along(belief, truth, [(21, 22)], 7.0)
    assert mission.cell == (20, 20) and mission.think()
    assert mission.next_position() == (20.0, 19.0) and mission.result.back_out_steps == 1


@pytest.mark.parametrize(("radius_m", "drives"), [(5.0, False), (6.0, True)])
def test_rover_does_not_step_onto_ground_it_cannot_judge(radius_m: float, drives: bool) -> None:
    # Seen in the 5 m runs of Experiment 2: a hazard two cells away diagonally (2.83 m) needs heights 5.66 m
    # away to be recognised. With a 5 m radius a diagonal step put it under the rover's body; now the rover
    # refuses such steps, which at 5 m leaves it nowhere to go. From 5.66 m up it can judge every next step.
    shape = (40, 40)
    hazard = np.zeros(shape, dtype=bool)
    hazard[20, 20] = True
    truth = truth_of(hazard, footprint=ROVER)
    mission = config(start_m=[10.0, 10.0], goal_m=[30.0, 30.0], sensor_radius_m=radius_m)
    result = run_mission(truth, blank_belief(shape, ROVER), mission)
    assert contacts(truth, result) == 0 and result.back_out_steps == 0 and result.reached_goal == drives


@pytest.mark.parametrize("strategy", ["fixed_lookahead", "most_unseen"])
def test_helicopter_lands_clear_of_the_route_and_the_rover_drives_around_it(strategy: str) -> None:
    hazard = np.zeros(SHAPE, dtype=bool)
    hazard[30, 10:41] = hazard[15:31, 10] = hazard[15:31, 40] = True
    truth, belief = truth_of(hazard, footprint=ROVER), blank_belief(SHAPE, ROVER)
    mission = Mission(truth, belief, config(strategy, start_m=[5.0, 25.0], goal_m=[55.0, 25.0]))
    keep_off = ROVER["half_width_m"] + ROVER["safety_margin_m"] + HELI["radius_m"]
    while mission.cell != mission.goal:
        flights = len(mission.result.flights)
        assert mission.think()
        if len(mission.result.flights) > flights:  # just landed: clear of the route it knew, goal included
            assert min(math.dist(belief.parked, cell) for cell in mission.plan_before_scan) > keep_off
        mission.move_to(mission.next_position())
        if belief.parked:  # the body (1.35 m) stays off the helicopter (0.6 m)
            assert math.dist(mission.position, belief.parked) >= ROVER["half_width_m"] + HELI["radius_m"]
    assert len(mission.result.flights) >= 2
