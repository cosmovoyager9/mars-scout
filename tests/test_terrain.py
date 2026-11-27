from pathlib import Path

import numpy as np

from marsscout.terrain import from_config, load_dem, resample_to_square, synthetic


def tilted_plane(rows: int, cols: int, cell_x: float, cell_y: float) -> np.ndarray:
    """Ground rising 0.10 m per metre east and 0.05 m per metre south."""
    y, x = np.mgrid[0:rows, 0:cols]
    return 0.10 * (x * cell_x) + 0.05 * (y * cell_y)


def test_synthetic_is_seeded() -> None:
    assert np.array_equal(synthetic(size=64, seed=7).height, synthetic(size=64, seed=7).height)
    assert not np.array_equal(synthetic(size=64, seed=1).height, synthetic(size=64, seed=2).height)


def test_small_synthetic_maps_work() -> None:
    # Regression: sizes below 40 used to crash (empty crater radius range).
    for size in (8, 16, 32, 39):
        assert np.isfinite(synthetic(size=size, seed=0).height).all()


def test_resample_shape_and_plane() -> None:
    # 2000 pixels of 0.9487 m cover 1896.4 m -> 1897 one-metre cells.
    assert resample_to_square(np.zeros((2000, 2000)), 0.9487, 1.0, 1.0).shape == (2000, 1897)

    square = resample_to_square(tilted_plane(50, 60, 0.9487, 1.0), 0.9487, 1.0, 1.0)
    d_rows, d_cols = np.gradient(square, 1.0)
    assert np.allclose(d_cols, 0.10) and np.allclose(d_rows, 0.05)


def test_load_dem_round_trip(tmp_path: Path) -> None:
    path = tmp_path / "dem.npz"
    np.savez(path, height=tilted_plane(40, 40, 0.95, 1.0), cell_x_m=0.95, cell_y_m=1.0)
    assert load_dem(path).shape == (40, 38)  # 39 * 0.95 = 37.05 m -> 38 cells


def test_from_config_reads_the_dem_file(tmp_path: Path) -> None:
    path = tmp_path / "dem.npz"
    np.savez(path, height=np.zeros((32, 32)), cell_x_m=1.0, cell_y_m=1.0)
    assert from_config({"dem_file": path, "cell_m": 1.0}).shape == (32, 32)
