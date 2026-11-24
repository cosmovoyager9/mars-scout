"""Top-down mission picture: terrain shading, what the rover has seen, hazards, and its path."""

from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LightSource

from marsscout.belief import Belief, Truth
from marsscout.sim import MissionResult


def plot_mission(truth: Truth, belief: Belief, result: MissionResult, title: str) -> plt.Figure:
    fig, ax = plt.subplots(figsize=(8, 8))
    cell_m = truth.terrain.cell_m
    shade = LightSource(azdeg=315, altdeg=45).hillshade(truth.terrain.height, dx=cell_m, dy=cell_m)
    ax.imshow(shade, cmap="gray", vmin=0, vmax=1)

    # Dim the ground the rover has not seen yet.
    unseen = np.ma.masked_where(belief.uncertainty == 0.0, np.ones_like(shade))
    ax.imshow(unseen, cmap="Blues", vmin=0, vmax=1, alpha=0.25)

    hazard_rows, hazard_cols = np.nonzero(truth.hazard)
    ax.scatter(hazard_cols, hazard_rows, s=1, c="red", label="true hazard")
    path = np.array(result.path)
    ax.plot(path[:, 1], path[:, 0], c="yellow", lw=1.5, label="rover path")
    ax.plot(*path[0][::-1], "o", c="lime", label="start")
    ax.plot(*path[-1][::-1], "*", c="cyan", ms=12, label="end")

    ax.set_title(title)
    ax.set_xlabel(f"column (x {cell_m:g} m, east)")
    ax.set_ylabel(f"row (x {cell_m:g} m, south)")
    legend = ax.legend(loc="lower left")
    legend.legend_handles[0].set_sizes([20])  # hazard dots are tiny on the map; enlarge only in the legend
    fig.tight_layout()
    return fig
