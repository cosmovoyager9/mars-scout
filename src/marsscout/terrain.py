"""Terrain height grids: real DEMs (from scripts/prepare_dem.py) or synthetic test terrain."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.ndimage import map_coordinates


@dataclass(frozen=True)
class Terrain:
    """Height map in metres on a grid of square cells. height[row, col]; row 0 is north."""

    height: np.ndarray
    cell_m: float

    @property
    def shape(self) -> tuple[int, int]:
        return self.height.shape


def _fractal_noise(n: int, beta: float, rng: np.random.Generator) -> np.ndarray:
    """Rolling terrain: white noise filtered so big hills dominate small bumps."""
    white = rng.standard_normal((n, n))
    fx = np.fft.fftfreq(n)[:, None]
    fy = np.fft.fftfreq(n)[None, :]
    f = np.sqrt(fx**2 + fy**2)
    f[0, 0] = 1.0  # avoids dividing by zero; the mean is removed below anyway
    field = np.real(np.fft.ifft2(np.fft.fft2(white) / f**beta))
    field -= field.mean()
    return field / field.std()


def synthetic(
    size: int = 200,
    cell_m: float = 1.0,
    seed: int = 0,
    relief_m: float = 2.0,
    beta: float = 2.4,
    n_craters: int = 6,
    n_rocks: int = 40,
) -> Terrain:
    """Mars-like test terrain: rolling relief + bowl craters with rims + small rocks."""
    rng = np.random.default_rng(seed)
    h = relief_m * _fractal_noise(size, beta, rng)
    rr, cc = np.mgrid[0:size, 0:size]

    for _ in range(n_craters):
        r0, c0 = rng.uniform(0, size, 2)
        radius = rng.uniform(4, max(4.0, size / 10))  # cells; the max() keeps tiny maps working
        depth = 0.2 * radius * cell_m
        d = np.hypot(rr - r0, cc - c0) / radius
        bowl = np.where(d < 1, -depth * (1 - d**2), 0.0)
        rim = 0.25 * depth * np.exp(-((d - 1) ** 2) / 0.02)
        h += bowl + rim

    for _ in range(n_rocks):
        r0, c0 = rng.uniform(0, size, 2)
        width = rng.uniform(0.5, 1.5)  # cells
        tall = rng.uniform(0.3, 1.0)  # metres
        h += tall * np.exp(-((rr - r0) ** 2 + (cc - c0) ** 2) / (2 * width**2))

    return Terrain(height=h, cell_m=cell_m)


def resample_to_square(height: np.ndarray, cell_x_m: float, cell_y_m: float, cell_m: float) -> np.ndarray:
    """Bilinear resampling from cell_x_m x cell_y_m pixels onto square cells of cell_m.

    Bilinear keeps tilted planes exactly planar. Meant for cell_m close to the pixel size;
    for much coarser cells it skips pixels instead of averaging them.
    """
    rows_in, cols_in = height.shape
    rows_out = int(np.floor((rows_in - 1) * cell_y_m / cell_m + 1e-9)) + 1
    cols_out = int(np.floor((cols_in - 1) * cell_x_m / cell_m + 1e-9)) + 1

    # Output cell centres, measured in input pixels.
    src_rows = np.arange(rows_out) * cell_m / cell_y_m
    src_cols = np.arange(cols_out) * cell_m / cell_x_m
    grid_rows, grid_cols = np.meshgrid(src_rows, src_cols, indexing="ij")
    return map_coordinates(height, [grid_rows, grid_cols], order=1, mode="nearest")


def load_dem(path: str | Path, cell_m: float = 1.0) -> Terrain:
    data = np.load(path)
    height = data["height"].astype(np.float64)
    square = resample_to_square(height, float(data["cell_x_m"]), float(data["cell_y_m"]), cell_m)
    return Terrain(height=square, cell_m=cell_m)


def from_config(terrain_cfg: dict[str, Any], seed: int) -> Terrain:
    source = terrain_cfg["source"]
    if source == "dem":
        return load_dem(terrain_cfg["dem_file"], cell_m=terrain_cfg["cell_m"])
    if source == "synthetic":
        return synthetic(size=terrain_cfg["synthetic_size"], cell_m=terrain_cfg["cell_m"], seed=seed)
    raise ValueError(f"unknown terrain source {source!r}; use 'dem' or 'synthetic'")

