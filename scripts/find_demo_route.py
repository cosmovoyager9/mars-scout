"""Find a demo route: a short stretch on which a helicopter scan changes the rover's plan.

Three steps, each a way to call this script. The result is for choosing an illustrative route, not a
result of the experiments.

    python scripts/find_demo_route.py                                   # 1. pairs where scouting helped most
    python scripts/find_demo_route.py --pair 15 --around 465 800         # 2. short stretches of one pair
    python scripts/find_demo_route.py --start 417 700 --goal 534 828     # 3. one stretch, with a picture

Step 1 ranks the pairs of a benchmark run by the route-cost difference of the scouting strategy
against no helicopter and draws the top ones. Step 2 runs candidate stretches with the core library,
without and with scouting; they start on the pair's lone route before `--around` (where the two routes
split) and end on either route beyond it. Printed per stretch: flights, how far each scan moved the
plan, how far apart the two driven routes are, how steep and how close to hazards the scouted route
runs, and both true costs.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from scipy.ndimage import distance_transform_edt
from summarize_benchmark import load_run

from marsscout.belief import Belief, Truth, prior_from_config
from marsscout.benchmark import fresh_copy
from marsscout.config import load_config
from marsscout.planners import Cell, track_cost
from marsscout.sim import Mission
from marsscout.terrain import from_config
from marsscout.traversability import clearance_m, slope_deg

OUT = Path("results/demo_candidates")
BODY_M = (
    1.5  # ground this close to the route ends up under the Gazebo rover's wheels (1.1-1.2 m off its centre)
)


def apart_m(a: np.ndarray, b: np.ndarray, cell_m: float) -> np.ndarray:
    """For every point of route a, the distance to the nearest point of route b."""
    return cell_m * np.array([np.hypot(*(b - point).T).min() for point in a])


def draw(ax: plt.Axes, truth: Truth, routes: list[np.ndarray], margin: int) -> None:
    """True ground cost in grey and true hazards in red, cropped around the routes."""
    points = np.vstack(routes)
    r0, c0 = np.maximum(np.floor(points.min(axis=0)).astype(int) - margin, 0)
    r1, c1 = np.ceil(points.max(axis=0)).astype(int) + margin
    extent = (c0 - 0.5, c1 - 0.5, r1 - 0.5, r0 - 0.5)
    ground = np.where(truth.hazard, np.nan, truth.ground)[r0:r1, c0:c1]
    ax.imshow(ground, cmap="Greys", vmin=1, vmax=2.5, extent=extent)
    ax.imshow(
        np.where(truth.hazard, 1.0, np.nan)[r0:r1, c0:c1], cmap=ListedColormap(["#c1121f"]), extent=extent
    )
    ax.set_xlabel("east (m)")
    ax.set_ylabel("south (m)")


def rank_pairs(args: argparse.Namespace, truth: Truth) -> None:
    folder = Path("results/benchmark") / args.name
    missions, reference = load_run(folder, [args.patch])
    gains = []
    for pair, cost in reference[args.patch].items():
        alone = float(missions[args.patch, "none", "corrected"][pair]["true_cost"])
        scouted = float(missions[args.patch, args.strategy, "corrected"][pair]["true_cost"])
        gains.append((100 * (scouted - alone) / cost, scouted - alone, pair))
    print(
        f"{args.patch} patch, run {args.name}, map corrected: route cost with {args.strategy} minus without, "
        "most improved first"
    )
    for rank, (percent, gap, pair) in enumerate(sorted(gains)[: args.top], 1):
        tracks = [
            np.load(folder / "routes" / f"{args.patch}_{pair:02d}_{s}_corrected.npz")
            for s in ("none", args.strategy)
        ]
        alone, scouted = tracks[0]["track"], tracks[1]["track"]
        apart = apart_m(alone, scouted, truth.terrain.cell_m)
        print(
            f"  {rank}. pair {pair}: {percent:+.2f} % of reference-route cost ({gap:+.1f} cost units); "
            "routes up to "
            f"{apart.max():.0f} m apart, {(apart > 5).sum():.0f} m of the lone route more than 5 m from the "
            "scouted one; "
            f"{len(tracks[1]['flights'])} flights"
        )
        fig, ax = plt.subplots(figsize=(9, 9))
        draw(ax, truth, [alone, scouted], margin=60)
        for k, flight in enumerate(tracks[1]["flights"]):
            ax.plot(flight[:, 1], flight[:, 0], color="#1baf7a", lw=1, label="flights" if k == 0 else None)
        ax.plot(alone[:, 1], alone[:, 0], color="#2a78d6", lw=2, label="route without a helicopter")
        ax.plot(
            scouted[:, 1],
            scouted[:, 0],
            color="#eb6834",
            lw=2,
            label=f"route with scouting ({args.strategy})",
        )
        ax.plot(*alone[0][::-1], "o", color="k", ms=9)
        ax.plot(*alone[-1][::-1], "*", color="k", ms=15)
        ax.set_title(
            f"{args.patch} patch, pair {pair}: scouting changed the route cost by {percent:+.2f} % of the "
            "reference "
            "route's cost\ntrue ground cost in grey (darker = costlier), true hazards red",
            fontsize=10,
        )
        ax.legend(fontsize=9)
        fig.tight_layout()
        fig.savefig(OUT / f"{args.patch}_pair{pair:02d}.png", dpi=110)
        plt.close(fig)


def drive(
    truth: Truth, prior: Belief, cfg: dict, start: Cell, goal: Cell, strategy: str
) -> tuple[Mission, list]:
    """Run one mission; also return the plan just before and just after every flight."""
    cell_m = truth.terrain.cell_m
    cfg["mission"]["start_m"], cfg["mission"]["goal_m"] = (
        [c * cell_m for c in start],
        [c * cell_m for c in goal],
    )
    cfg["scouting"]["strategy"] = strategy
    mission, around_scans = Mission(truth, fresh_copy(prior), cfg), []
    while (
        mission.cell != mission.goal
        and mission.result.steps < cfg["mission"]["max_steps"]
        and mission.think()
    ):
        if len(mission.result.flights) > len(around_scans):
            around_scans.append((mission.plan_before_scan, mission.plan))
        mission.move_to(mission.next_position())
    return mission, around_scans


def compare(truth: Truth, prior: Belief, cfg: dict, start: Cell, goal: Cell, strategy: str) -> dict:
    (alone, _), (scouted, around_scans) = (
        drive(truth, prior, cfg, start, goal, s) for s in ("none", strategy)
    )
    cell_m = truth.terrain.cell_m
    lone_track, scout_track = np.array(alone.result.track), np.array(scouted.result.track)
    apart = apart_m(lone_track, scout_track, cell_m)
    on_route = np.zeros(truth.hazard.shape, dtype=bool)
    on_route[tuple(np.rint(scout_track).astype(int).T)] = True
    near = distance_transform_edt(~on_route) * cell_m <= BODY_M
    return {
        "alone": alone,
        "scouted": scouted,
        "around_scans": around_scans,
        "reached": alone.result.reached_goal and scouted.result.reached_goal,
        "plan_moved_m": [
            float(apart_m(np.array(after), np.array(before), cell_m).max()) for before, after in around_scans
        ],
        "apart_max_m": float(apart.max()),
        "apart_5m_m": float((apart > 5).sum() * cell_m),
        "steepest_deg": float(slope_deg(truth.terrain.height, cell_m)[near].max()),
        "clear_m": float(clearance_m(truth.hazard, cell_m)[on_route].min()),
        "cost_alone": float(track_cost(truth.ground, lone_track)),
        "cost_scouted": float(track_cost(truth.ground, scout_track)),
    }


def describe(start: Cell, goal: Cell, c: dict, cell_m: float) -> str:
    moved = ", ".join(f"{m:.0f}" for m in c["plan_moved_m"]) or "-"
    change = 100 * (c["cost_scouted"] / c["cost_alone"] - 1)
    return (
        f"start {start} goal {goal} ({cell_m * math.dist(start, goal):.0f} m): reached {c['reached']}, "
        f"{len(c['scouted'].result.flights)} flights, plan moved by up to [{moved}] m at the scans, "
        f"driven routes up to {c['apart_max_m']:.0f} m apart ({c['apart_5m_m']:.0f} m more than 5 m apart), "
        f"scouted route: steepest ground within {BODY_M} m {c['steepest_deg']:.1f} deg, nearest true hazard "
        f"{c['clear_m']:.1f} m; "
        f"true cost alone {c['cost_alone']:.1f}, scouted {c['cost_scouted']:.1f} ({change:+.1f} %)"
    )


def stretch_picture(truth: Truth, start: Cell, goal: Cell, c: dict, path: Path) -> None:
    lone_track, scout_track = np.array(c["alone"].result.track), np.array(c["scouted"].result.track)
    flights = [np.array(flight) for flight in c["scouted"].result.flights]
    fig, ax = plt.subplots(figsize=(9, 8))
    draw(ax, truth, [lone_track, scout_track, *flights], margin=40)
    for k, (before, after) in enumerate(c["around_scans"]):
        ax.plot(
            *np.array(before).T[::-1],
            color="#7a5cd6",
            lw=1.2,
            ls="--",
            label="plan just before a scan" if k == 0 else None,
        )
        ax.plot(
            *np.array(after).T[::-1],
            color="#1baf7a",
            lw=1.2,
            ls="--",
            label="plan just after it" if k == 0 else None,
        )
    for k, flight in enumerate(flights):
        ax.plot(
            *flight.T[::-1],
            color="#00b4d8",
            lw=1,
            marker=".",
            label="flights (take-off, target, landing)" if k == 0 else None,
        )
    ax.plot(*lone_track.T[::-1], color="#2a78d6", lw=2.2, label="driven without a helicopter")
    ax.plot(*scout_track.T[::-1], color="#eb6834", lw=2.2, label="driven with scouting")
    ax.plot(*start[::-1], "o", color="k", ms=9)
    ax.plot(*goal[::-1], "*", color="k", ms=15)
    ax.set_title(
        "Demo stretch (chosen to illustrate a case where scouting changes the route)\n"
        "true ground cost in grey (darker = costlier), true hazards red; dot = start, star = goal",
        fontsize=10,
    )
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    print(f"wrote {path}")


def stretches(args: argparse.Namespace, truth: Truth, prior: Belief, cfg: dict) -> None:
    routes = Path("results/benchmark") / args.name / "routes"
    lone = np.load(routes / f"{args.patch}_{args.pair:02d}_none_corrected.npz")["track"]
    scouted = np.load(routes / f"{args.patch}_{args.pair:02d}_{args.strategy}_corrected.npz")["track"]
    cell_m, split, onward = truth.terrain.cell_m, np.array(args.around), lone[-1] - lone[0]
    starts = [
        point
        for point in lone[::20]
        if 60 <= math.dist(point, split) <= args.reach_m and point @ onward < split @ onward
    ]
    ends = [point for route in (lone, scouted) for point in route[::20] if point @ onward > split @ onward]
    for start in (tuple(round(v) for v in point) for point in starts):
        for goal in (tuple(round(v) for v in point) for point in ends):
            if args.min_m <= cell_m * math.dist(start, goal) <= args.max_m:
                print(
                    describe(start, goal, compare(truth, prior, cfg, start, goal, args.strategy), cell_m),
                    flush=True,
                )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", default="main", help="benchmark run to take pairs and routes from")
    parser.add_argument("--patch", default="rough")
    parser.add_argument("--strategy", default="most_unseen")
    parser.add_argument("--top", type=int, default=3, help="step 1: how many pairs to show")
    parser.add_argument("--pair", type=int, help="step 2: the pair whose route is cut into stretches")
    parser.add_argument(
        "--around",
        type=int,
        nargs=2,
        metavar=("SOUTH", "EAST"),
        help="step 2: cell where the two routes split",
    )
    parser.add_argument(
        "--reach-m", type=float, default=160.0, help="step 2: starts lie up to this far before the split"
    )
    parser.add_argument("--min-m", type=float, default=150.0)
    parser.add_argument("--max-m", type=float, default=200.0)
    parser.add_argument("--start", type=int, nargs=2, help="step 3: start cell of the one stretch")
    parser.add_argument("--goal", type=int, nargs=2)
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    cfg = load_config("configs/default.yaml", args.patch)
    cfg["mission"]["map_correction"] = "corrected"
    terrain = from_config(cfg["terrain"])
    truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
    prior = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"])

    if args.start:
        start, goal = tuple(args.start), tuple(args.goal)
        result = compare(truth, prior, cfg, start, goal, args.strategy)
        print(describe(start, goal, result, terrain.cell_m))
        stretch_picture(
            truth,
            start,
            goal,
            result,
            OUT / f"{args.patch}_stretch_{start[0]}_{start[1]}_{goal[0]}_{goal[1]}.png",
        )
    elif args.pair is not None:
        stretches(args, truth, prior, cfg)
    else:
        rank_pairs(args, truth)


if __name__ == "__main__":
    main()
