import numpy as np

from marsscout.belief import Belief, Truth, reveal, reveal_along
from marsscout.helicopter import Helicopter, can_fly, fly, known_pads, recharge, safe_pads
from marsscout.terrain import Terrain

HELI = {"max_flight_s": 90.0, "max_range_m": 300.0, "speed_m_s": 5.0, "takeoff_landing_s": 20.0, "recharge_steps": 200,
        "max_landing_slope_deg": 10.0, "max_landing_step_m": 0.13, "pad_radius_m": 2.0, "scan_radius_m": 4.0}
TRAV = {"max_slope_deg": 30.0, "max_roughness_m": 0.1, "max_step_m": 0.4, "window_cells": 3}
FOOT = {"half_width_m": 1.35, "turning_radius_m": 1.9, "soft_cost": 1.0}


def test_flight_uses_battery_and_recharges_while_the_rover_drives() -> None:
    heli = Helicopter(cell=(0, 0), battery_s=90.0)
    there_and_back = [(0, 100), (0, 50)]  # 150 m: 20 s + 150 / 5 = 50 s
    assert can_fly(heli, there_and_back, 1.0, HELI)
    fly(heli, there_and_back, 1.0, HELI)
    assert heli.cell == (0, 50) and heli.battery_s == 40.0 and heli.flown_m == 150.0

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
    truth = Truth.from_terrain(Terrain(height, 1.0), TRAV, FOOT)
    pads = safe_pads(truth, HELI)
    assert pads[30, 10] and not pads[10, 11] and not pads[20, 30]
    # The rock also tilts its direct neighbours, so it spoils pads up to 1 + 2 m away.
    assert pads[10, 14] and not pads[10, 13]

    belief = Belief(Terrain(np.zeros((40, 40)), 1.0), np.ones((40, 40)), np.ones((40, 40)), np.zeros((40, 40), dtype=bool))
    assert not known_pads(pads, belief.uncertainty == 0.0, 1.0, HELI).any()
    reveal(belief, truth, center=(30, 10), radius_cells=7.0)
    known = known_pads(pads, belief.uncertainty == 0.0, 1.0, HELI)
    # Heights are seen 7 m out, cost and hazard about 5 m out (they need the neighbours), so a 2 m pad fits up to 2 m out.
    assert known[30, 10] and known[30, 12] and not known[30, 14]


def test_scan_reveals_a_strip_under_the_flight_and_makes_its_pads_known() -> None:
    shape = (60, 80)
    truth = Truth(Terrain(np.zeros(shape), 1.0), np.full(shape, 1.5), np.zeros(shape, dtype=bool))
    belief = Belief(Terrain(np.zeros(shape), 1.0), np.ones(shape), np.ones(shape), np.zeros(shape, dtype=bool))
    known_cells, changed = reveal_along(belief, truth, [(10, 10), (10, 60), (40, 60)], 8.0)
    assert belief.seen[18, 33] and not belief.seen[19, 33]  # heights: 8 m to each side
    seen = belief.uncertainty == 0.0
    assert seen[10, 10:61].all() and seen[10:41, 60].all()  # under both legs
    assert seen[15, 35] and seen[25, 55] and not seen[17, 35] and not seen[25, 53]  # cost and hazard: two cells less
    assert np.array_equal(np.sort(known_cells), np.flatnonzero(seen)) and np.array_equal(changed, np.flatnonzero(seen))  # cost 1 -> 1.5

    known = known_pads(safe_pads(truth, HELI), seen, 1.0, HELI)
    assert known[40, 60] and not known[45, 60]  # it can land at the end of its own scan, not beyond it
