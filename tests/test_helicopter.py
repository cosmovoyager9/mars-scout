import numpy as np

from marsscout.belief import Belief, Truth, reveal
from marsscout.helicopter import Helicopter, can_fly, fly, known_pads, recharge, safe_pads
from marsscout.terrain import Terrain

HELI = {"max_flight_s": 90.0, "max_range_m": 300.0, "speed_m_s": 5.0, "takeoff_landing_s": 20.0, "recharge_steps": 200,
        "max_landing_slope_deg": 10.0, "max_landing_step_m": 0.13, "pad_radius_m": 2.0}
TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}


def test_flight_uses_battery_and_recharges_while_the_rover_drives() -> None:
    heli = Helicopter(cell=(0, 0), battery_s=90.0)
    there_and_back = [(0, 100), (0, 50)]  # 150 m: 20 s + 150 / 5 = 50 s
    assert can_fly(heli, there_and_back, 1.0, HELI)
    fly(heli, there_and_back, 1.0, HELI)
    assert heli.cell == (0, 50) and heli.battery_s == 40.0 and heli.flown_m == 150.0 and heli.flights == 1

    assert not can_fly(heli, [(0, 200)], 1.0, HELI)  # 150 m needs 50 s, only 40 s left
    for _ in range(200):
        recharge(heli, HELI)
    assert heli.battery_s == 90.0 and can_fly(heli, [(0, 200)], 1.0, HELI)


def test_range_limit_holds_even_with_a_full_battery() -> None:
    fast = {**HELI, "speed_m_s": 50.0}
    assert not can_fly(Helicopter(cell=(0, 0), battery_s=90.0), [(0, 301)], 1.0, fast)


def test_pads_need_gentle_ground_all_around_and_must_have_been_seen() -> None:
    height = np.zeros((40, 40))
    height[:, 25:] = 0.3 * np.arange(15)  # a 17 degree ramp east of column 25
    height[10, 10] = 0.5  # a rock
    truth = Truth.from_terrain(Terrain(height, 1.0), TRAV)
    pads = safe_pads(truth, HELI)
    assert pads[30, 10] and not pads[10, 11] and not pads[20, 30]
    # The rock also tilts its direct neighbours, so it spoils pads up to 1 + 2 m away.
    assert pads[10, 14] and not pads[10, 13]

    belief = Belief(Terrain(np.zeros((40, 40)), 1.0), np.ones((40, 40)), np.ones((40, 40)), np.zeros((40, 40), dtype=bool))
    assert not known_pads(pads, belief, HELI).any()
    reveal(belief, truth, center=(30, 10), radius_cells=5.0)
    known = known_pads(pads, belief, HELI)
    assert known[30, 10] and known[30, 13] and not known[30, 14]  # 3 + 2 = 5: the pad just fits in the seen circle
