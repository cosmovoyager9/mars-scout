"""How wrong is the real orbital DEM? CTX DEM minus HiRISE (averaged to the same 20 m cells)
on both patches: size of the height error and how fast it changes with distance.
Basis for the prior's noise settings. Needs the files from fetch_dem.sh and fetch_ctx.sh.

    python scripts/ctx_error.py
"""

from __future__ import annotations

import subprocess
import tempfile
from pathlib import Path

import numpy as np

from dem_io import read_dem, slope_deg

CTX = "data/raw/ctx/ctx_on_hirise_grid_20m.tif"
WINDOWS = {"landing": (4589825, 1094025, 4591825, 1092025), "rough": (4581325, 1096525, 4583325, 1094525)}
BLOCK = 20  # HiRISE pixels per CTX cell
CELL_X_M = 20 * np.cos(np.radians(18.46))  # ground width of a 20 m map cell at Jezero
LAGS_CELLS = (1, 2, 3, 5, 10, 20)


def crop_ctx(window: tuple[int, int, int, int]) -> np.ndarray:
    with tempfile.TemporaryDirectory() as tmp:
        crop = Path(tmp) / "ctx.tif"
        subprocess.run(["gdal_translate", "-q", "-projwin", *map(str, window), CTX, str(crop)], check=True)
        return read_dem(crop)


def main() -> None:
    for name, window in WINDOWS.items():
        ctx = crop_ctx(window)
        hirise = read_dem(Path(f"data/raw/jezero_{name}_2km.tif"))
        rows, cols = ctx.shape
        blocks = hirise.reshape(rows, BLOCK, cols, BLOCK).mean(axis=(1, 3))
        error = ctx - blocks
        offset = error.mean()
        print(f"{name}: mean offset {offset:+.2f} m, RMS error with the offset {np.sqrt(np.mean(error**2)):.2f} m")
        error -= offset  # a uniform shift changes no slope, so it is not part of the prior's noise
        print(f"  offset removed: spread (std) {error.std():.2f} m, "
              f"1st/99th percentile {np.percentile(error, 1):+.1f}/{np.percentile(error, 99):+.1f} m")
        for lag in LAGS_CELLS:
            diffs = np.concatenate([(error[lag:] - error[:-lag]).ravel(), (error[:, lag:] - error[:, :-lag]).ravel()])
            correlation = 1 - 0.5 * np.mean(diffs**2) / error.var()
            print(f"  {20 * lag:4d} m apart: RMS difference {np.sqrt(np.mean(diffs**2)):.2f} m, correlation {correlation:.2f}")
            if 20 * lag == 100:
                # White noise through a Gaussian filter of width w has correlation exp(-d^2 / (4 w^2)) at distance d.
                width_100 = 100 / (2 * np.sqrt(-np.log(correlation)))
        print(f"  Gaussian filter width that gives the measured correlation at 100 m: {width_100:.0f} m")
        for label, height in (("CTX", ctx), ("HiRISE blocks", blocks)):
            slope = slope_deg(height, CELL_X_M, 20.0)
            print(f"  slope at 20 m, {label}: median {np.median(slope):.1f} deg, p95 {np.percentile(slope, 95):.1f} deg")


if __name__ == "__main__":
    main()
