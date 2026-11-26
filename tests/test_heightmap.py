import numpy as np

from marsscout.heightmap import PIXEL_MAX, from_terrain
from marsscout.terrain import Terrain, synthetic


def test_padded_to_power_of_two_plus_one() -> None:
    terrain = Terrain(height=np.arange(200 * 190, dtype=float).reshape(200, 190), cell_m=1.0)
    hm = from_terrain(terrain)
    assert hm.pixels.shape == (257, 257) and hm.pixels.dtype == np.uint16
    # The padding repeats the last real row and column, so it adds no relief.
    assert (hm.pixels[200:, :190] == hm.pixels[199, :190]).all()
    assert (hm.pixels[:200, 190:] == hm.pixels[:200, 189:190]).all()
    assert from_terrain(synthetic(size=257)).pixels.shape == (257, 257)


def test_heights_survive_the_16_bit_image() -> None:
    terrain = synthetic(size=200, seed=3)
    hm = from_terrain(terrain)
    assert hm.pixels.min() == 0 and hm.pixels.max() == PIXEL_MAX
    error = hm.z()[:200, :200] + hm.z0_m - terrain.height
    assert np.abs(error).max() <= hm.relief_m / PIXEL_MAX / 2 + 1e-12


def test_world_frame_is_east_north_from_the_middle_pixel() -> None:
    hm = from_terrain(synthetic(size=200, cell_m=0.5))
    assert hm.side_m == 128.0
    assert hm.to_world(128, 128) == (0.0, 0.0)
    assert hm.to_world(0, 0) == (-64.0, 64.0)  # north-west corner: west is -x, north is +y
    assert hm.to_grid(*hm.to_world(37.5, 150.25)) == (37.5, 150.25)
