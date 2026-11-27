"""How wrong is the real orbital DEM? CTX DEM minus HiRISE on each patch: size of the height
error and how fast it changes with distance. HiRISE is averaged to CTX's 20 m cells, once as
is and once smoothed to CTX's real resolution (about 105 m, Kirk et al. 2020). The second set
of numbers is the basis for the simulated prior's noise settings.
Needs the files from fetch_dem.sh and fetch_ctx.sh.

    python scripts/ctx_error.py
"""

from __future__ import annotations

import subprocess
import tempfile
from pathlib import Path

import numpy as np
from dem_io import read_dem, slope_deg
from scipy.ndimage import uniform_filter

CTX = "data/raw/ctx/ctx_on_hirise_grid_20m.tif"
WINDOWS = {
    "landing": (4589825, 1094025, 4591825, 1092025),
    "rough": (4581325, 1096525, 4583325, 1094525),
    "rugged": (4579325, 1097525, 4581325, 1095525),
}
BLOCK = 20  # HiRISE pixels per CTX cell
SMOOTH_CELLS = 5  # 100 m boxcar, the odd width closest to CTX's 105 m resolution
CELL_X_M = 20 * np.cos(np.radians(18.46))  # ground width of a 20 m map cell at Jezero
LAGS_CELLS = (1, 2, 3, 5, 10, 20)


def crop_ctx(window: tuple[int, int, int, int]) -> np.ndarray:
    with tempfile.TemporaryDirectory() as tmp:
        crop = Path(tmp) / "ctx.tif"
        subprocess.run(["gdal_translate", "-q", "-projwin", *map(str, window), CTX, str(crop)], check=True)
        return read_dem(crop)


def ctx_and_hirise_blocks(name: str) -> tuple[np.ndarray, np.ndarray]:
    """The patch's CTX cells and the HiRISE heights averaged over the same cells."""
    ctx = crop_ctx(WINDOWS[name])
    hirise = read_dem(Path(f"data/raw/jezero_{name}_2km.tif"))
    return ctx, hirise.reshape(ctx.shape[0], BLOCK, ctx.shape[1], BLOCK).mean(axis=(1, 3))


def describe_error(label: str, error: np.ndarray) -> None:
    offset = error.mean()
    print(
        f"  against {label}: mean offset {offset:+.2f} m, RMS error with the offset "
        f"{np.sqrt(np.mean(error**2)):.2f} m"
    )
    error = error - offset  # a uniform shift changes no slope, so it is not part of the prior's noise
    print(
        f"    offset removed: spread (std) {error.std():.2f} m, "
        f"1st/99th percentile {np.percentile(error, 1):+.1f}/{np.percentile(error, 99):+.1f} m"
    )
    for lag in LAGS_CELLS:
        diffs = np.concatenate(
            [(error[lag:] - error[:-lag]).ravel(), (error[:, lag:] - error[:, :-lag]).ravel()]
        )
        correlation = 1 - 0.5 * np.mean(diffs**2) / error.var()
        print(
            f"    {20 * lag:4d} m apart: RMS difference {np.sqrt(np.mean(diffs**2)):.2f} m, correlation "
            f"{correlation:.2f}"
        )
        if 20 * lag == 100:
            # White noise through a Gaussian filter of width w has correlation exp(-d^2 / (4 w^2)) at distance
            # d.
            print(
                "    Gaussian filter width that gives this correlation: "
                f"{100 / (2 * np.sqrt(-np.log(correlation))):.0f} m"
            )


def main() -> None:
    for name in WINDOWS:
        ctx, blocks = ctx_and_hirise_blocks(name)
        print(name)
        describe_error("HiRISE 20 m block means", ctx - blocks)
        # The filter is wrong near the patch edge (no data beyond it), so drop a margin of its width.
        smooth = uniform_filter(blocks, size=SMOOTH_CELLS, mode="nearest")
        inner = (slice(SMOOTH_CELLS, -SMOOTH_CELLS),) * 2
        describe_error(f"HiRISE smoothed over {20 * SMOOTH_CELLS} m", (ctx - smooth)[inner])
        for label, height in (("CTX", ctx), ("HiRISE blocks", blocks), ("HiRISE smoothed", smooth)):
            slope = slope_deg(height, CELL_X_M, 20.0)
            print(
                f"  slope at 20 m, {label}: median {np.median(slope):.1f} deg, p95 "
                f"{np.percentile(slope, 95):.1f} deg"
            )


if __name__ == "__main__":
    main()
