import numpy as np

from marsscout.terrain import synthetic
from marsscout.traversability import (
    cost_map,
    hazard_mask,
    inflation,
    roughness_m,
    slope_deg,
    step_height_m,
    traversability_maps,
)


def tilted_plane(rows: int = 12, cols: int = 12) -> np.ndarray:
    row, col = np.mgrid[0:rows, 0:cols].astype(float)
    return 0.3 * row - 0.5 * col


def test_slope_uses_cell_size() -> None:
    _, col = np.mgrid[0:10, 0:10].astype(float)
    assert np.allclose(slope_deg(col, cell_m=1.0), 45.0)
    assert np.allclose(slope_deg(col, cell_m=2.0), np.degrees(np.arctan(0.5)))


def test_roughness_ignores_tilt_but_sees_a_bump() -> None:
    assert np.allclose(roughness_m(tilted_plane())[2:-2, 2:-2], 0.0)
    height = np.zeros((21, 21))
    height[10, 10] = 0.5
    rough = roughness_m(height)
    assert rough[10, 10] > 0.1
    assert rough[0, 0] == 0.0


def test_step_ignores_even_slope() -> None:
    # Raw neighbour differences reach 0.8 m here, but the tilt explains all of it.
    assert np.allclose(step_height_m(tilted_plane())[1:-1, 1:-1], 0.0)


def test_step_sees_a_rock_and_a_ledge_at_full_height() -> None:
    rock = tilted_plane()
    rock[6, 6] += 1.0
    assert np.isclose(step_height_m(rock)[6, 6], 1.0)

    # A 0.40 m ledge reads 0.40 m, on flat ground and on a 22 degree slope alike.
    for ground in (np.zeros((8, 10)), np.tile(0.4 * np.arange(10.0), (8, 1))):
        ledge = ground.copy()
        ledge[:, 5:] += 0.40
        assert np.allclose(step_height_m(ledge)[:, 4:6], 0.40)
        assert np.allclose(step_height_m(ledge)[:, :3], 0.0)


def test_inflation_blocks_the_rover_half_width_and_fades_out_to_the_turning_radius() -> None:
    hazard = np.zeros((9, 9), dtype=bool)
    hazard[4, 4] = True
    extra = inflation(hazard, 1.0, half_width_m=1.35, turning_radius_m=1.9, soft_cost=1.0)
    assert (
        np.isinf(extra[4, 4]) and np.isinf(extra[4, 5]) and np.isinf(extra[5, 5])
    )  # 0, 0.5 and 0.91 m clear
    assert np.isclose(extra[4, 6], (1.9 - 1.5) / (1.9 - 1.35))  # 1.5 m clear: in the soft zone
    assert extra[4, 7] == 0.0  # 2.5 m clear
    assert np.all(inflation(np.zeros((3, 3), dtype=bool), 1.0, 1.35, 1.9, 1.0) == 0.0)
    # A safety margin pushes both zones out by that much.
    wider = inflation(
        hazard, 1.0, half_width_m=1.35, turning_radius_m=1.9, soft_cost=1.0, safety_margin_m=0.4
    )
    assert (
        np.isinf(wider[4, 6]) and np.isinf(wider[5, 6]) and wider[4, 7] == 0.0
    )  # 1.5 and 1.74 m clear: now no-go


def test_hazard_limits_are_strict() -> None:
    slope = np.array([30.0, 30.1, 0.0, 0.0])
    rough = np.array([0.1, 0.0, 0.11, 0.0])
    step = np.array([0.4, 0.0, 0.0, 0.41])
    assert hazard_mask(slope, rough, step, 30.0, 0.1, 0.4).tolist() == [False, True, True, True]


def test_cost_values() -> None:
    slope = np.array([0.0, 15.0, 0.0, 10.0])
    rough = np.array([0.0, 0.0, 0.1, 0.0])
    hazard = np.array([False, False, False, True])
    cost = cost_map(slope, rough, hazard, max_slope_deg=30.0, max_roughness_m=0.2)
    assert cost[:3].tolist() == [1.0, 1.5, 1.5]
    assert np.isinf(cost[3])


def test_maps_on_synthetic_terrain() -> None:
    terrain = synthetic(size=64, seed=0)
    cost, hazard = traversability_maps(terrain, max_slope_deg=20.0, max_roughness_m=0.2, max_step_m=0.3)
    assert hazard.any() and not hazard.all()
    assert np.isinf(cost[hazard]).all()
    assert (cost[~hazard] >= 1.0).all()
