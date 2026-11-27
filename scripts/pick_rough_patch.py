"""Pick the rough terrain patch by a fixed rule (see docs/DATA.md).

For every 2 km window of the CTX DEM (20 m) on a 500 m step, remove the window's
best-fit plane and score it by the 95th-percentile slope of what remains. The pick is
the window whose score is closest to the 90th percentile of all scores.

    bash scripts/fetch_ctx.sh          # once, ~90 MB
    python scripts/pick_rough_patch.py

Writes results/rough_patch_windows.csv and docs/figures/rough_patch_candidates.png.
"""

from __future__ import annotations

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from dem_io import map_m_to_deg, read_dem, slope_deg
from matplotlib.colors import LightSource
from matplotlib.patches import Rectangle

CTX_ON_GRID = Path("data/raw/ctx/ctx_on_hirise_grid_20m.tif")
GRID_X0, GRID_Y0 = 4577385.0, 1106605.0  # upper-left corner of CTX_ON_GRID (map metres)
CELL = 20.0
LANDING = (4589825.0, 1094025.0)  # upper-left corner of the landing patch (map metres)
WIN = 2000.0
STEP = 500.0
OUT_CSV = Path("results/rough_patch_windows.csv")
OUT_MAP = Path("docs/figures/rough_patch_candidates.png")


def remove_tilt(h: np.ndarray, cell_x: float, cell_y: float) -> np.ndarray:
    rows, cols = h.shape
    y, x = np.mgrid[0:rows, 0:cols]
    design = np.column_stack([np.ones(h.size), x.ravel() * cell_x, y.ravel() * cell_y])
    coeffs, *_ = np.linalg.lstsq(design, h.ravel(), rcond=None)
    return (h.ravel() - design @ coeffs).reshape(rows, cols)


def slope_stats(h: np.ndarray, y_top: float) -> dict[str, float]:
    # The map is true-scale at the equator, so east-west cells shrink by cos(latitude).
    cell_x = CELL * np.cos(np.radians(map_m_to_deg(y_top - WIN / 2)))
    plain = slope_deg(h, cell_x, CELL)[1:-1, 1:-1]  # drop one-sided edge differences
    detrended = slope_deg(remove_tilt(h, cell_x, CELL), cell_x, CELL)[1:-1, 1:-1]
    return {
        "median_deg": float(np.median(plain)),
        "p95_deg": float(np.percentile(plain, 95)),
        "detrended_p95_deg": float(np.percentile(detrended, 95)),
        "relief_m": float(h.max() - h.min()),
    }


def window(dem: np.ndarray, x: float, y_top: float) -> np.ndarray | None:
    r0 = round((GRID_Y0 - y_top) / CELL)
    c0 = round((x - GRID_X0) / CELL)
    n = round(WIN / CELL)
    if r0 < 0 or c0 < 0 or r0 + n > dem.shape[0] or c0 + n > dem.shape[1]:
        return None
    return dem[r0 : r0 + n, c0 : c0 + n]


def overlaps_landing(x: float, y_top: float) -> bool:
    lx, ly = LANDING
    return x < lx + WIN and lx < x + WIN and y_top - WIN < ly and ly - WIN < y_top


def describe(x: float, y_top: float, h: np.ndarray) -> dict[str, float]:
    row = {"ulx": x, "uly": y_top, "lat_c": map_m_to_deg(y_top - WIN / 2), "lon_c": map_m_to_deg(x + WIN / 2)}
    row.update(slope_stats(h, y_top))
    row["dist_landing_m"] = float(np.hypot(x - LANDING[0], y_top - LANDING[1]))
    return row


def score_all_windows(dem: np.ndarray) -> list[dict[str, float]]:
    candidates = []
    for i in range(-60, 61):  # +-30 km covers the whole grid
        for j in range(-60, 61):
            x, y_top = LANDING[0] + STEP * i, LANDING[1] + STEP * j
            h = window(dem, x, y_top)
            if h is not None and np.isfinite(h).all() and not overlaps_landing(x, y_top):
                candidates.append(describe(x, y_top, h))
    return candidates


def closest_to(candidates: list[dict[str, float]], target: float) -> list[dict[str, float]]:
    """Sorted by distance of the score to target; ties go to the window nearest the landing patch."""
    return sorted(candidates, key=lambda r: (abs(r["detrended_p95_deg"] - target), r["dist_landing_m"]))


def print_row(label: str, r: dict[str, float]) -> None:
    projwin = f"{r['ulx']:.0f} {r['uly']:.0f} {r['ulx'] + WIN:.0f} {r['uly'] - WIN:.0f}"
    print(
        f"{label:<14} {projwin:>32}  {r['lat_c']:>7.4f},{r['lon_c']:>8.4f} "
        f"{r['median_deg']:>7.2f} {r['p95_deg']:>6.2f} {r['detrended_p95_deg']:>9.2f} "
        f"{r['relief_m']:>8.0f} {r['dist_landing_m'] / 1000:>7.1f}"
    )


def save_map(dem: np.ndarray, boxes: list[tuple[str, str, float, float]]) -> None:
    """The CTX DEM as shaded relief with the named windows (label, colour, upper-left x, y) drawn on it."""
    fig, ax = plt.subplots(figsize=(8, 8))
    extent = (GRID_X0, GRID_X0 + CELL * dem.shape[1], GRID_Y0 - CELL * dem.shape[0], GRID_Y0)
    ax.imshow(
        LightSource(azdeg=315, altdeg=45).hillshade(
            np.nan_to_num(dem, nan=np.nanmean(dem)), dx=CELL, dy=CELL
        ),
        cmap="gray",
        extent=extent,
    )
    for label, colour, x, y_top in boxes:
        ax.add_patch(Rectangle((x, y_top - WIN), WIN, WIN, fill=False, edgecolor=colour, lw=2, label=label))
    ax.set_title("CTX DEM around the landing site: candidate 2 km windows")
    ax.set_xlabel("map x (m)")
    ax.set_ylabel("map y (m)")
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(OUT_MAP, dpi=110)


def main() -> None:
    dem = read_dem(CTX_ON_GRID)
    dem[dem < -1e30] = np.nan  # NoData

    candidates = score_all_windows(dem)
    OUT_CSV.parent.mkdir(exist_ok=True)
    with OUT_CSV.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(candidates[0]))
        writer.writeheader()
        writer.writerows(candidates)

    scores = np.array([r["detrended_p95_deg"] for r in candidates])
    landing = describe(*LANDING, window(dem, *LANDING))
    print(f"candidate windows: {len(candidates)}  (all scores in {OUT_CSV})")
    print(
        f"score (detrended p95): min {scores.min():.2f}, median {np.median(scores):.2f}, max "
        f"{scores.max():.2f} deg"
    )
    print(
        f"landing patch score is at the {100 * (scores < landing['detrended_p95_deg']).mean():.1f}th "
        "percentile"
    )
    print()
    print(
        f"{'':<14} {'-projwin ulx uly lrx lry':>32}  {'lat,lon centre':>16} {'median':>7} {'p95':>6} "
        f"{'score':>9} {'relief m':>8} {'dist km':>7}"
    )
    print_row("landing patch", landing)
    boxes = [("landing patch", "#2a78d6", *LANDING)]
    for q, colour in ((75, "#eda100"), (90, "#e34948"), (97.5, "#eda100")):
        target = float(np.percentile(scores, q))
        pick = closest_to(candidates, target)[0]
        print_row(f"{q}th ({target:.2f})" + (" PICK" if q == 90 else ""), pick)
        label = (
            "rough patch (90th percentile of scores)"
            if q == 90
            else "75th and 97.5th percentile"
            if q == 75
            else "_nolegend_"
        )
        boxes.append((label, colour, pick["ulx"], pick["uly"]))
    # The original rule ranked windows by plain p95 slope; its pick sat on one large regional slope and was
    # rejected.
    plain = np.array([r["p95_deg"] for r in candidates])
    first = min(candidates, key=lambda r: abs(r["p95_deg"] - np.percentile(plain, 90)))
    print_row("first pick", first)
    boxes.append(("first pick (original rule, rejected)", "#6b6a64", first["ulx"], first["uly"]))
    save_map(dem, boxes)

    print("\nnext-closest to the 90th percentile (fallbacks if the pick fails the HiRISE check):")
    for k, r in enumerate(closest_to(candidates, float(np.percentile(scores, 90)))[1:4], start=2):
        print_row(f"  #{k}", r)


if __name__ == "__main__":
    main()
