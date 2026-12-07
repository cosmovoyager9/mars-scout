"""Print-size copies of three figures for the report, in report/figures/.

    python report/make_result_figures.py

The two result figures are drawn by the repository's own scripts (scripts/plot_benchmark.py,
scripts/analyze_experiment2.py) on a smaller canvas, so the same text prints larger; the numbers are theirs.
The titles are left to the captions. The hazard map draws every hazard cell 9 cells wide, to show in print.
"""

from __future__ import annotations

import contextlib
import io
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.figure import Figure
from scipy.ndimage import maximum_filter

sys.path.insert(0, "scripts")
import analyze_experiment2
import plot_benchmark

from marsscout.belief import Truth
from marsscout.config import load_config
from marsscout.terrain import from_config

OUT = Path("report/figures")
subplots, savefig = plt.subplots, Figure.savefig


def on_canvas(size: tuple[float, float], name: str, draw) -> None:
    """Run a script's drawing function with its canvas set to `size` and its picture saved under `name`."""
    plt.subplots = lambda *args, **kwargs: subplots(*args, **{**kwargs, "figsize": size})

    def save(fig, path, **kwargs):
        fig.suptitle("")  # the caption says it
        savefig(fig, OUT / name, **{**kwargs, "dpi": 300, "bbox_inches": "tight", "pad_inches": 0.05})

    Figure.savefig = save
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            draw()
    finally:
        plt.subplots, Figure.savefig = subplots, savefig
    print("wrote", OUT / name)


def hazard_map() -> None:
    cfg = load_config("configs/default.yaml", "rough")
    truth = Truth.from_terrain(from_config(cfg["terrain"]), cfg["traversability"], cfg["footprint"])
    fig, ax = plt.subplots(figsize=(3.4, 3.4), constrained_layout=True)
    ax.imshow(maximum_filter(truth.hazard, size=9), cmap="gray_r", interpolation="nearest")
    ax.set_xlabel("column (cells of about 1 m, east)", fontsize=8)
    ax.set_ylabel("row (cells of 1 m, south)", fontsize=8)
    ax.tick_params(labelsize=7)
    fig.savefig(OUT / "rough_hazards.png", dpi=300)
    print("wrote", OUT / "rough_hazards.png")


if __name__ == "__main__":
    on_canvas((4.6, 3.6), "benchmark_main.png", plot_benchmark.plot_main)
    on_canvas((7.0, 6.2), "experiment2_radius.png", analyze_experiment2.main)
    hazard_map()
