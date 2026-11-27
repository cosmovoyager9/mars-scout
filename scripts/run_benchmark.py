"""Run the benchmark: every start/goal pair with every strategy, with and without map correction, one mission
at a time. One CSV row (outcome + metrics) and one saved route per mission; a rerun skips
missions already done. Summarise with scripts/summarize_benchmark.py.

    python scripts/run_benchmark.py --name main
    python scripts/run_benchmark.py --name smoke --patches rough --pairs 2    # quick check
    python scripts/run_benchmark.py --name sens_scan_20 --variant scan_20 --patches rough --pairs 15

A variant (configs/sensitivity.yaml, or another file given with --variants) changes one setting.
The start/goal pairs are the 50 per patch that the first benchmark drew (configs/pairs/), so every
run uses the same ones; a pair with no route on the run's true map gets no missions.

Output in results/benchmark/<name>/: pairs_<patch>.csv, missions.csv, routes/*.npz
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np
import yaml

from marsscout.belief import Truth, prior_from_config
from marsscout.benchmark import fresh_copy, load_pairs
from marsscout.config import load_config, override
from marsscout.metrics import mission_metrics, step_lengths_m
from marsscout.planners import astar, smooth, track_cost
from marsscout.sim import run_mission
from marsscout.terrain import from_config
from marsscout.traversability import limit_ratio

FIELDS = [
    "patch",
    "pair",
    "strategy",
    "map_correction",
    "failed",
    "hazard_entries",
    "true_cost",
    "length_m",
    "wasted_cost",
    "wasted_length",
    "exposure_m",
    "in_excluded_box",
    "steps",
    "replans",
    "flights",
    "flown_m",
    "bias_updates",
    "blocked_cells",
    "back_out_steps",
    "planning_s",
    "wall_s",
]


def reference_routes(path: Path, pairs: list, truth: Truth, reach: int) -> list[tuple[float, float]]:
    """Cost and length of the reference route on the true map for each pair: what a rover knowing
    everything would drive, planned and straightened by the same rules. Computed once and kept in
    a CSV next to the pairs. nan where no route exists."""
    if not path.exists():
        with open(path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "pair",
                    "start_row",
                    "start_col",
                    "goal_row",
                    "goal_col",
                    "reference_cost",
                    "reference_length_m",
                ]
            )
            for i, (start, goal) in enumerate(pairs):
                route = astar(truth.cost, start, goal)
                legs = smooth(truth.cost, route, reach) if route else None
                cost = float(track_cost(truth.ground, legs)) if route else math.nan
                length_m = float(step_lengths_m(legs, truth.terrain.cell_m).sum()) if route else math.nan
                writer.writerow([i, *start, *goal, repr(cost), repr(length_m)])
    with open(path, newline="") as f:
        return [(float(row["reference_cost"]), float(row["reference_length_m"])) for row in csv.DictReader(f)]


def run_patch(
    patch: str, args: argparse.Namespace, variant: dict, out: Path, done: set, writer: csv.DictWriter
) -> None:
    cfg = load_config(args.config, patch)
    override(cfg, variant)
    bench = cfg["benchmark"]
    terrain = from_config(cfg["terrain"])
    pairs = load_pairs(Path("configs/pairs") / f"{patch}.csv")[: args.pairs]
    truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
    prior = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"])
    ratio = limit_ratio(terrain, **cfg["traversability"])
    reach = round(cfg["mission"]["shortcut_reach_m"] / terrain.cell_m)
    reference = reference_routes(out / f"pairs_{patch}.csv", pairs, truth, reach)

    for i, (start, goal) in enumerate(pairs):
        if not math.isfinite(reference[i][0]):
            continue
        cfg["mission"]["start_m"] = [start[0] * terrain.cell_m, start[1] * terrain.cell_m]
        cfg["mission"]["goal_m"] = [goal[0] * terrain.cell_m, goal[1] * terrain.cell_m]
        for strategy in bench["strategies"]:
            for correction in bench["map_corrections"]:
                if (patch, str(i), strategy, correction) in done:
                    continue
                cfg["scouting"]["strategy"], cfg["mission"]["map_correction"] = strategy, correction
                tic = time.perf_counter()
                result = run_mission(truth, fresh_copy(prior), cfg)
                wall_s = time.perf_counter() - tic
                writer.writerow(
                    {
                        "patch": patch,
                        "pair": i,
                        "strategy": strategy,
                        "map_correction": correction,
                        **mission_metrics(
                            truth, ratio, result.track, goal, *reference[i], bench["exclude_boxes"]
                        ),
                        "steps": result.steps,
                        "replans": result.replans,
                        "flights": len(result.flights),
                        "flown_m": result.flown_m,
                        "bias_updates": result.bias_updates,
                        "blocked_cells": result.blocked_cells,
                        "back_out_steps": result.back_out_steps,
                        "planning_s": round(result.planning_s, 2),
                        "wall_s": round(wall_s, 2),
                    }
                )
                np.savez_compressed(
                    out / "routes" / f"{patch}_{i:02d}_{strategy}_{correction}.npz",
                    track=np.array(result.track),
                    flights=np.array(result.flights).reshape(-1, 3, 2),
                )
                print(
                    f"{patch} pair {i:2d} {strategy:18s} {correction:11s} reached {result.reached_goal}, "
                    f"{result.steps} steps, {len(result.flights)} flights, {wall_s:.0f} s",
                    flush=True,
                )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--name", required=True, help="output folder under results/benchmark/")
    parser.add_argument("--patches", nargs="+", default=["landing", "rough", "rugged"])
    parser.add_argument("--pairs", type=int, help="use only the first N pairs")
    parser.add_argument("--variant", help="a variant from the variants file")
    parser.add_argument("--variants", default="configs/sensitivity.yaml", help="file of variants")
    args = parser.parse_args()
    variant = {}
    if args.variant:
        with open(args.variants, encoding="utf-8") as f:
            variant = yaml.safe_load(f)[args.variant]

    out = Path("results/benchmark") / args.name
    (out / "routes").mkdir(parents=True, exist_ok=True)
    missions = out / "missions.csv"
    done = set()
    if missions.exists():
        with open(missions, newline="") as f:
            done = {
                (row["patch"], row["pair"], row["strategy"], row["map_correction"])
                for row in csv.DictReader(f)
            }

    with open(
        missions, "a", newline="", buffering=1
    ) as f:  # line-buffered: a stopped run loses no finished mission
        writer = csv.DictWriter(f, FIELDS)
        if not done:
            writer.writeheader()
        for patch in args.patches:
            run_patch(patch, args, variant, out, done, writer)
    print(f"finished; results in {out}")


if __name__ == "__main__":
    main()
