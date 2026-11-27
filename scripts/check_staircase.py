"""Post hoc check (2026-11-27, not in the analysis plan): do the benchmark's results depend on the grid's staircase effect?

The simulator moves the rover between neighbouring cells, so every route is made of moves in 8
directions and is up to 8.2 % longer than the straight line it approximates (0 % along the 8
directions, most at 22.5 degrees off them). Driven routes and best routes share this, but not
necessarily by the same amount. Here each route is cut into stretches of `--stretch` moves and
every stretch counts with its straight-line length instead of its grid length (same mean cost
per metre). The straightened route is an estimate, not a route that was driven or checked for
hazards. The paired differences of the analysis plan are then computed again with it.

Also counted: sharp turns (two moves in a row that differ by 90 degrees or more), which would
show a rover dithering between routes.

    python scripts/check_staircase.py --name main | tee results/benchmark/main/staircase.txt
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from marsscout.belief import Truth
from marsscout.config import load_config
from marsscout.metrics import paired_bootstrap
from marsscout.planners import astar, path_cost
from marsscout.terrain import from_config
from summarize_benchmark import PLANNERS, STRATEGIES, load_run


def straightened(cost: np.ndarray, path: np.ndarray, stretch: int, cell_m: float) -> tuple[float, float, float]:
    """Route cost with every stretch counted at its straight-line length, that length, and the grid length (m)."""
    total_cost = straight_m = grid_m = 0.0
    for i in range(0, len(path) - 1, stretch):
        piece = path[i : i + stretch + 1]
        grid = float(np.hypot(*np.diff(piece, axis=0).T).sum())
        chord = float(np.hypot(*(piece[-1] - piece[0])))
        total_cost += path_cost(cost, [tuple(cell) for cell in piece]) * chord / grid
        straight_m += chord * cell_m
        grid_m += grid * cell_m
    return total_cost, straight_m, grid_m


def sharp_turns(path: np.ndarray) -> int:
    moves = np.diff(path, axis=0)
    return int((np.sum(moves[1:] * moves[:-1], axis=1) <= 0).sum())  # dot product <= 0: 90 degrees or more apart


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    parser.add_argument("--stretch", type=int, nargs="+", default=[10, 20, 40], help="moves per straightened stretch")
    args = parser.parse_args()
    folder = Path("results/benchmark") / args.name
    missions, best = load_run(folder)

    for patch in sorted(best, reverse=True):
        cfg = load_config("configs/default.yaml", patch)
        terrain = from_config(cfg["terrain"], cfg["seed"])
        truth = Truth.from_terrain(terrain, cfg["traversability"])
        pairs = sorted(best[patch])
        routes = {(strategy, planner): [np.load(folder / "routes" / f"{patch}_{i:02d}_{strategy}_{planner}.npz")["path"] for i in pairs]
                  for strategy in STRATEGIES for planner in PLANNERS}  # fmt: skip
        best_routes = [np.array(astar(truth.cost, tuple(route[0]), tuple(route[-1]))) for route in routes["none", "prior"]]
        for i, route in zip(pairs, best_routes):  # the same best routes as in the benchmark
            assert abs(path_cost(truth.cost, [tuple(cell) for cell in route]) - best[patch][i]) < 1e-6

        print(f"\n{patch} patch, {len(pairs)} pairs")
        print("  sharp turns (90 degrees or more) per route, mean: best routes "
              f"{np.mean([sharp_turns(r) for r in best_routes]):.2f}; "
              + "; ".join(f"{s}/{p} {np.mean([sharp_turns(r) for r in routes[s, p]]):.2f}" for p in PLANNERS for s in STRATEGIES))
        for stretch in args.stretch:
            print(f"\n  == stretches of {stretch} moves")
            best_s = np.array([straightened(truth.cost, r, stretch, terrain.cell_m) for r in best_routes])
            print(f"  grid length over straightened length, mean: best routes {100 * (best_s[:, 2] / best_s[:, 1] - 1).mean():+.2f} %")
            done = {key: np.array([straightened(truth.cost, r, stretch, terrain.cell_m) for r in routes[key]]) for key in routes}
            grid = {key: np.array([float(missions[patch, *key][i]["true_cost"]) for i in pairs]) for key in routes}
            as_run_best = np.array([best[patch][i] for i in pairs])

            def compare(a: tuple[str, str], b: tuple[str, str]) -> str:
                as_run = paired_bootstrap(100 * (grid[a] - grid[b]) / as_run_best)
                straight = paired_bootstrap(100 * (done[a][:, 0] - done[b][:, 0]) / best_s[:, 0])
                return (f"as run {as_run[0]:+.2f} % [{as_run[1]:+.2f}, {as_run[2]:+.2f}]"
                        f" | straightened {straight[0]:+.2f} % [{straight[1]:+.2f}, {straight[2]:+.2f}] of best-route cost")

            for planner in PLANNERS:
                print(f"  planner {planner}: grid length over straightened length, mean: "
                      + ", ".join(f"{s} {100 * (done[s, planner][:, 2] / done[s, planner][:, 1] - 1).mean():+.2f} %" for s in STRATEGIES))
                for a, b in (("fixed_lookahead", "none"), ("uncertainty_driven", "none"), ("uncertainty_driven", "fixed_lookahead")):
                    print(f"    {a} - {b}: {compare((a, planner), (b, planner))}")
            print("  bias-corrected planner against the uncorrected one, same strategy")
            for strategy in STRATEGIES:
                print(f"    {strategy}: {compare((strategy, 'bias_corrected'), (strategy, 'prior'))}")

if __name__ == "__main__":
    main()
