"""Demo route: short stretches of a benchmark pair's route on which a scan changes the rover's plan.

Candidates start on the pair's route without a helicopter and end on it or on the scouted route, a
straight-line distance of --min-m to --max-m apart, near --around (the place where the two routes
split). Each is run with the core library, without and with scouting. Printed per candidate: flights,
how far the first scan moved the plan, how far apart the two driven routes are, and their true costs.
For choosing an illustrative demo route, not a result.

    python scripts/find_demo_stretch.py --pair 15 --around 465 800
    python scripts/find_demo_stretch.py --start 400 700 --goal 540 850     # one stretch, with a picture
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import distance_transform_edt

from find_demo_routes import apart_cells
from marsscout.belief import Truth, prior_from_config
from marsscout.benchmark import fresh_copy
from marsscout.config import load_config
from marsscout.planners import Cell, track_cost
from marsscout.sim import Mission
from marsscout.terrain import from_config
from marsscout.traversability import slope_deg

BODY_M = 1.5  # ground this close to the route ends up under the Gazebo rover's wheels (they are 1.1-1.2 m off its centre)


def drive(truth: Truth, prior, cfg: dict, start: Cell, goal: Cell, strategy: str) -> tuple[Mission, list[tuple[list[Cell], list[Cell]]]]:
    """Run one mission; also return the plan just before and just after every flight."""
    cfg["mission"]["start_m"], cfg["mission"]["goal_m"] = [c * truth.terrain.cell_m for c in start], [c * truth.terrain.cell_m for c in goal]
    cfg["scouting"]["strategy"] = strategy
    mission, around_scans = Mission(truth, fresh_copy(prior), cfg), []
    while mission.cell != mission.goal and mission.result.steps < cfg["mission"]["max_steps"] and mission.think():
        if len(mission.result.flights) > len(around_scans):
            around_scans.append((mission.plan_before_scan, mission.plan))
        mission.move_to(mission.next_position())
    return mission, around_scans


def route_mask(route: np.ndarray, shape: tuple[int, int]) -> np.ndarray:
    mask = np.zeros(shape, dtype=bool)
    rows, cols = np.rint(route).astype(int).T
    mask[rows, cols] = True
    return mask


def compare(truth: Truth, prior, cfg: dict, start: Cell, goal: Cell, strategy: str) -> dict:
    (alone, _), (scouted, around_scans) = drive(truth, prior, cfg, start, goal, "none"), drive(truth, prior, cfg, start, goal, strategy)
    lone_route, scout_route = np.array(alone.result.track), np.array(scouted.result.track)
    apart = apart_cells(lone_route, scout_route) * truth.terrain.cell_m
    moved = [float(apart_cells(np.array(after), np.array(before)).max()) * truth.terrain.cell_m for before, after in around_scans]
    near = distance_transform_edt(~route_mask(scout_route, truth.hazard.shape)) * truth.terrain.cell_m <= BODY_M
    clear = distance_transform_edt(~truth.hazard) * truth.terrain.cell_m
    return {"alone": alone, "scouted": scouted, "around_scans": around_scans,
            "steepest_deg": float(slope_deg(truth.terrain.height, truth.terrain.cell_m)[near].max()), "clear_m": float(clear[route_mask(scout_route, truth.hazard.shape)].min()),
            "flights": len(scouted.result.flights), "plan_moved_m": moved,
            "apart_max_m": float(apart.max()), "apart_5m_m": float((apart > 5).sum() * truth.terrain.cell_m),
            "ok": alone.result.reached_goal and scouted.result.reached_goal,
            "cost_alone": float(track_cost(truth.cost, lone_route)), "cost_scouted": float(track_cost(truth.cost, scout_route))}  # fmt: skip


def describe(start: Cell, goal: Cell, c: dict, cell_m: float) -> str:
    moved = ", ".join(f"{m:.0f}" for m in c["plan_moved_m"]) or "-"
    return (f"start {start} goal {goal} ({cell_m * math.dist(start, goal):.0f} m): reached {c['ok']}, {c['flights']} flights, plan moved by up to [{moved}] m at the scans, "
            f"driven routes up to {c['apart_max_m']:.0f} m apart ({c['apart_5m_m']:.0f} m more than 5 m apart), "
            f"scouted route: steepest ground within {BODY_M} m {c['steepest_deg']:.1f} deg, nearest true hazard {c['clear_m']:.1f} m; "
            f"true cost alone {c['cost_alone']:.1f}, scouted {c['cost_scouted']:.1f} ({100 * (c['cost_scouted'] / c['cost_alone'] - 1):+.1f} %)")  # fmt: skip


def picture(truth: Truth, start: Cell, goal: Cell, c: dict, out: Path) -> None:
    lone_route, scout_route = np.array(c["alone"].result.track), np.array(c["scouted"].result.track)
    cells = np.vstack([lone_route, scout_route, *(np.array(f) for f in c["scouted"].result.flights)])
    r0, c0 = np.maximum(np.floor(cells.min(axis=0)).astype(int) - 40, 0)
    r1, c1 = np.ceil(cells.max(axis=0)).astype(int) + 40
    fig, ax = plt.subplots(figsize=(9, 8))
    extent = (c0, c1, r1, r0)
    ax.imshow(np.where(truth.hazard, np.nan, truth.cost)[r0:r1, c0:c1], cmap="Greys", vmin=1, vmax=2.5, extent=extent)
    ax.imshow(np.where(truth.hazard, 1.0, np.nan)[r0:r1, c0:c1], cmap="Reds", vmin=0, vmax=1.3, extent=extent)
    for k, (before, after) in enumerate(c["around_scans"]):
        ax.plot(*np.array(before).T[::-1], color="#7a5cd6", lw=1.2, ls="--", label="plan just before a scan" if k == 0 else None)
        ax.plot(*np.array(after).T[::-1], color="#1baf7a", lw=1.2, ls="--", label="plan just after it" if k == 0 else None)
    for k, flight in enumerate(c["scouted"].result.flights):
        ax.plot(*np.array(flight).T[::-1], color="#00b4d8", lw=1, marker=".", label="flights (take-off, target, landing)" if k == 0 else None)
    ax.plot(*lone_route.T[::-1], color="#2a78d6", lw=2.2, label="driven without a helicopter")
    ax.plot(*scout_route.T[::-1], color="#eb6834", lw=2.2, label="driven with scouting")
    ax.plot(*start[::-1], "o", color="k", ms=9)
    ax.plot(*goal[::-1], "*", color="k", ms=15)
    ax.set_title("Demo stretch (chosen to illustrate a case where scouting changes the route)\n"
                 "true driving cost in grey (darker = costlier), true hazards red; dot = start, star = goal", fontsize=10)
    ax.set_xlabel("east (m)")
    ax.set_ylabel("south (m)")
    ax.legend(fontsize=8, loc="best")
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    print(f"wrote {out}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--patch", default="rough")
    parser.add_argument("--pair", type=int)
    parser.add_argument("--around", type=int, nargs=2, metavar=("SOUTH", "EAST"), help="cell where the pair's two routes split")
    parser.add_argument("--reach-m", type=float, default=160.0, help="starts lie on the lone route up to this far before the split")
    parser.add_argument("--min-m", type=float, default=150.0)
    parser.add_argument("--max-m", type=float, default=200.0)
    parser.add_argument("--strategy", default="uncertainty_driven")
    parser.add_argument("--start", type=int, nargs=2)
    parser.add_argument("--goal", type=int, nargs=2)
    args = parser.parse_args()
    cfg = load_config("configs/default.yaml", args.patch)
    cfg["mission"]["unseen_cost"] = "bias_corrected"
    terrain = from_config(cfg["terrain"], cfg["seed"])
    truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
    prior = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"])

    if args.start:
        start, goal = tuple(args.start), tuple(args.goal)
        result = compare(truth, prior, cfg, start, goal, args.strategy)
        print(describe(start, goal, result, terrain.cell_m))
        out = Path("results/demo_candidates")
        out.mkdir(parents=True, exist_ok=True)
        picture(truth, start, goal, result, out / f"{args.patch}_stretch_{start[0]}_{start[1]}_{goal[0]}_{goal[1]}.png")
        return

    routes = Path("results/benchmark/main/routes")
    lone = np.load(routes / f"{args.patch}_{args.pair:02d}_none_bias_corrected.npz")["track"]
    scouted = np.load(routes / f"{args.patch}_{args.pair:02d}_{args.strategy}_bias_corrected.npz")["track"]
    split = np.array(args.around)
    starts = [tuple(round(v) for v in cell) for cell in lone[::20] if 60 <= math.dist(cell, split) <= args.reach_m and cell @ (lone[-1] - lone[0]) < split @ (lone[-1] - lone[0])]
    ends = [tuple(round(v) for v in cell) for route in (lone, scouted) for cell in route[::20] if cell @ (lone[-1] - lone[0]) > split @ (lone[-1] - lone[0])]
    for start in starts:
        for goal in ends:
            if args.min_m <= terrain.cell_m * math.dist(start, goal) <= args.max_m:
                print(describe(start, goal, compare(truth, prior, cfg, start, goal, args.strategy), terrain.cell_m), flush=True)


if __name__ == "__main__":
    main()
