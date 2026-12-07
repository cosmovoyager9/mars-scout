"""Figure for the report: one benchmark mission just before and just after one helicopter scan.

    python report/make_scan_figure.py --pair 2 --flight 2

Replays the mission with the core library (rough patch, most unseen, map corrected, as in the main run)
and stops at the chosen flight. The mission was chosen to illustrate; it is not a result.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

sys.path.insert(0, "scripts")
from run_benchmark import fresh_copy, load_pairs

from marsscout.belief import Truth, prior_from_config
from marsscout.config import load_config
from marsscout.sim import Mission
from marsscout.terrain import from_config

MARGIN = 35  # cells shown around the stretch where the two plans differ
NO_GO_CELLS = 2.25  # centre-to-centre distance from a hazard cell that the rover keeps (1.75 m from its edge)


def stop_at_flight(mission: Mission, flight: int, max_steps: int):
    """Drive until flight number `flight` has been made; return what was known and planned just before it."""
    while mission.cell != mission.goal and mission.result.steps < max_steps:
        known, flights = mission.belief.known.copy(), len(mission.result.flights)
        if not mission.think():
            break
        if len(mission.result.flights) > flights == flight:
            return known, np.array(mission.plan_before_scan), np.array(mission.plan)
        mission.move_to(mission.next_position())
    raise SystemExit("the mission has no such flight")


def panel(ax, hazard_known, seen, plan, other, window, title):
    rows, cols = window
    no_go = distance_transform_edt(~hazard_known) <= NO_GO_CELLS
    shade = np.where(hazard_known, 3, np.where(no_go, 2, np.where(seen, 1, 0)))[rows, cols]
    ax.imshow(
        shade,
        cmap=ListedColormap(["#d9d9d9", "#ffffff", "#f5b7b1", "#c0392b"]),
        vmin=0,
        vmax=3,
        extent=(cols.start, cols.stop, rows.stop, rows.start),
        interpolation="nearest",
    )
    if other is not None:
        ax.plot(other[:, 1], other[:, 0], color="#555555", lw=1.0, ls="--", label="plan before the scan")
    ax.plot(
        plan[:, 1],
        plan[:, 0],
        color="#1a7f37",
        lw=1.6,
        label="plan after the scan" if other is not None else "plan",
    )
    ax.set_title(title, fontsize=9)
    ax.set_xlim(cols.start, cols.stop)
    ax.set_ylim(rows.stop, rows.start)
    ax.set_xlabel("column (cells of about 1 m, east)", fontsize=8)
    ax.tick_params(labelsize=7)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--pair", type=int, default=2)
    parser.add_argument("--flight", type=int, default=2, help="0 is the first flight")
    parser.add_argument("--out", default="report/figures/scan_example.png")
    args = parser.parse_args()

    cfg = load_config("configs/default.yaml", "rough")
    terrain = from_config(cfg["terrain"])
    truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
    prior = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"])
    start, goal = load_pairs(Path("configs/pairs/rough.csv"))[args.pair]
    cfg["mission"]["start_m"], cfg["mission"]["goal_m"] = list(map(float, start)), list(map(float, goal))
    cfg["scouting"]["strategy"], cfg["mission"]["map_correction"] = "most_unseen", "corrected"
    mission = Mission(truth, fresh_copy(prior), cfg)
    known_before, before, after = stop_at_flight(mission, args.flight, cfg["mission"]["max_steps"])
    known_after = mission.belief.known

    differ = before[cKDTree(after).query(before)[0] > 5]
    low, high = differ.min(axis=0) - MARGIN, differ.max(axis=0) + MARGIN
    side = max(high - low)
    low = np.maximum((low + high - side) // 2, 0)
    window = (slice(low[0], low[0] + side), slice(low[1], low[1] + side))
    revealed = known_after & ~known_before & truth.hazard
    print(
        f"pair {args.pair}, flight {args.flight}, rover at {mission.cell}, step {mission.result.steps}: "
        f"cells revealed {int((known_after & ~known_before).sum())}, true hazard cells among them "
        f"{int(revealed.sum())} (in the window {int(revealed[window].sum())}), seed {cfg['seed']}"
    )

    fig, axes = plt.subplots(1, 2, figsize=(7.0, 3.7), sharey=True, constrained_layout=True)
    panel(
        axes[0],
        known_before & truth.hazard,
        known_before,
        before,
        None,
        window,
        "(a) before the scan",
    )
    panel(
        axes[1],
        known_after & truth.hazard,
        known_after,
        after,
        before,
        window,
        "(b) after the scan",
    )
    axes[0].set_ylabel("row (cells of 1 m, south)", fontsize=8)
    axes[1].legend(fontsize=7, loc="best", framealpha=0.9)
    fig.savefig(args.out, dpi=300, bbox_inches="tight", pad_inches=0.05)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
