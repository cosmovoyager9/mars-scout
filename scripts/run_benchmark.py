"""Run the benchmark: every start/goal pair with every strategy and both planners, one mission
at a time. One CSV row and one saved route per mission; a rerun skips missions already done.

    python scripts/run_benchmark.py --name main
    python scripts/run_benchmark.py --name smoke --patches rough --pairs 2    # quick check

Output in results/benchmark/<name>/: pairs_<patch>.csv, missions.csv, routes/*.npz
"""

from __future__ import annotations

import argparse
import csv
import time
from pathlib import Path

import numpy as np

from marsscout.belief import Truth, prior_from_config
from marsscout.benchmark import fresh_copy, sample_pairs
from marsscout.config import load_config
from marsscout.planners import astar, path_cost
from marsscout.sim import run_mission
from marsscout.terrain import from_config

FIELDS = ["patch", "pair", "strategy", "unseen_cost", "reached_goal", "steps", "risk_events", "replans",
          "flights", "flown_m", "bias_updates", "planning_s", "wall_s"]


def save_pairs(path: Path, pairs: list, truth: Truth) -> None:
    """The pairs with the best route on the true map (what a rover knowing everything would drive)."""
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["pair", "start_row", "start_col", "goal_row", "goal_col", "best_cost", "best_length_m"])
        for i, (start, goal) in enumerate(pairs):
            best = astar(truth.cost, start, goal)
            length_m = truth.terrain.cell_m * float(np.hypot(*np.diff(np.array(best), axis=0).T).sum())
            writer.writerow([i, *start, *goal, f"{path_cost(truth.cost, best):.3f}", f"{length_m:.1f}"])


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--name", required=True, help="output folder under results/benchmark/")
    parser.add_argument("--patches", nargs="+", default=["landing", "rough"])
    parser.add_argument("--pairs", type=int, help="use only the first N pairs")
    args = parser.parse_args()

    out = Path("results/benchmark") / args.name
    (out / "routes").mkdir(parents=True, exist_ok=True)
    missions = out / "missions.csv"
    done = set()
    if missions.exists():
        with open(missions, newline="") as f:
            done = {(row["patch"], row["pair"], row["strategy"], row["unseen_cost"]) for row in csv.DictReader(f)}

    with open(missions, "a", newline="") as f:
        writer = csv.DictWriter(f, FIELDS)
        if not done:
            writer.writeheader()
        for patch in args.patches:
            cfg = load_config(args.config, patch)
            bench = cfg["benchmark"]
            terrain = from_config(cfg["terrain"], cfg["seed"])
            truth = Truth.from_terrain(terrain, cfg["traversability"])
            prior = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"])
            pairs = sample_pairs(truth, bench)[: args.pairs]
            if not (out / f"pairs_{patch}.csv").exists():
                save_pairs(out / f"pairs_{patch}.csv", pairs, truth)

            for i, (start, goal) in enumerate(pairs):
                cfg["mission"]["start_m"] = [start[0] * terrain.cell_m, start[1] * terrain.cell_m]
                cfg["mission"]["goal_m"] = [goal[0] * terrain.cell_m, goal[1] * terrain.cell_m]
                for strategy in bench["strategies"]:
                    for unseen_cost in bench["unseen_costs"]:
                        if (patch, str(i), strategy, unseen_cost) in done:
                            continue
                        cfg["scouting"]["strategy"], cfg["mission"]["unseen_cost"] = strategy, unseen_cost
                        tic = time.perf_counter()
                        result = run_mission(truth, fresh_copy(prior), cfg)
                        wall_s = time.perf_counter() - tic
                        writer.writerow({
                            "patch": patch, "pair": i, "strategy": strategy, "unseen_cost": unseen_cost,
                            "reached_goal": result.reached_goal, "steps": result.steps, "risk_events": result.risk_events,
                            "replans": result.replans, "flights": len(result.flights), "flown_m": f"{result.flown_m:.1f}",
                            "bias_updates": result.bias_updates, "planning_s": f"{result.planning_s:.2f}", "wall_s": f"{wall_s:.2f}",
                        })
                        f.flush()
                        np.savez_compressed(out / "routes" / f"{patch}_{i:02d}_{strategy}_{unseen_cost}.npz",
                                            path=np.array(result.path), flights=np.array(result.flights).reshape(-1, 3, 2))
                        print(f"{patch} pair {i:2d} {strategy:18s} {unseen_cost:14s} reached {result.reached_goal}, "
                              f"{result.steps} steps, {len(result.flights)} flights, {wall_s:.0f} s", flush=True)


if __name__ == "__main__":
    main()
