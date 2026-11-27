"""Demo candidates: the benchmark pairs on a patch where scouting changed the rover's route most.

Ranks the pairs of a run by the route-cost difference of a scouting strategy against no helicopter
(same planner) and draws the top ones: route without and with scouting on the true cost map, with
the flights. For choosing an illustrative demo route, not a result.

    python scripts/find_demo_routes.py            # rough patch, main run, bias-corrected planner
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from marsscout.belief import Truth
from marsscout.config import load_config
from marsscout.terrain import from_config
from summarize_benchmark import load_run


def apart_cells(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """For every cell of route a, the distance to the nearest cell of route b."""
    return np.array([np.hypot(*(b - cell).T).min() for cell in a])


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", default="main")
    parser.add_argument("--patch", default="rough")
    parser.add_argument("--planner", default="bias_corrected")
    parser.add_argument("--top", type=int, default=3)
    args = parser.parse_args()
    folder = Path("results/benchmark") / args.name
    out = Path("results/demo_candidates")
    out.mkdir(parents=True, exist_ok=True)
    missions, best = load_run(folder, [args.patch])
    cfg = load_config("configs/default.yaml", args.patch)
    terrain = from_config(cfg["terrain"], cfg["seed"])
    truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])

    def route(pair: int, strategy: str) -> dict:
        return np.load(folder / "routes" / f"{args.patch}_{pair:02d}_{strategy}_{args.planner}.npz")

    rows = []
    for pair in sorted(best[args.patch]):
        alone = missions[args.patch, "none", args.planner][pair]
        for strategy in ("fixed_lookahead", "uncertainty_driven"):
            scouted = missions[args.patch, strategy, args.planner][pair]
            gap = float(scouted["true_cost"]) - float(alone["true_cost"])
            rows.append((100 * gap / best[args.patch][pair], gap, pair, strategy))
    rows.sort()
    print(f"{args.patch} patch, run {args.name}, planner {args.planner}: route cost with scouting minus without, most improved first")
    shown: list[tuple[float, float, int, str]] = []
    for percent, gap, pair, strategy in rows:
        if pair in {r[2] for r in shown}:
            continue  # one picture per pair: its better strategy
        shown.append((percent, gap, pair, strategy))
        if len(shown) == args.top:
            break

    for rank, (percent, gap, pair, strategy) in enumerate(shown, 1):
        alone, scouted = route(pair, "none")["track"], route(pair, strategy)
        with_scout, flights = scouted["track"], scouted["flights"]
        apart = apart_cells(alone, with_scout) * terrain.cell_m
        split = int(np.argmax(apart > 5))  # first cell of the lone route more than 5 m from the scouted one
        print(f"  {rank}. pair {pair}, {strategy}: {percent:+.2f} % of best-route cost ({gap:+.1f} cost units); routes up to {apart.max():.0f} m apart, "
              f"{(apart > 5).sum() * terrain.cell_m:.0f} m of the lone route more than 5 m from the scouted one, first after {split} moves; {len(flights)} flights")
        fig, ax = plt.subplots(figsize=(9, 9))
        cells = np.vstack([alone, with_scout])
        r0, c0 = np.maximum(np.floor(cells.min(axis=0)).astype(int) - 60, 0)
        r1, c1 = np.ceil(cells.max(axis=0)).astype(int) + 60
        shade = ax.imshow(np.where(truth.hazard, np.nan, truth.cost)[r0:r1, c0:c1], cmap="Greys", vmin=1, vmax=2.5, extent=(c0, c1, r1, r0))
        ax.imshow(np.where(truth.hazard, 1.0, np.nan)[r0:r1, c0:c1], cmap="Reds", vmin=0, vmax=1.3, extent=(c0, c1, r1, r0))
        for k, flight in enumerate(flights):
            ax.plot(flight[:, 1], flight[:, 0], color="#1baf7a", lw=1, label="flights (take-off, target, landing)" if k == 0 else None)
        ax.plot(alone[:, 1], alone[:, 0], color="#2a78d6", lw=2, label="route without a helicopter")
        ax.plot(with_scout[:, 1], with_scout[:, 0], color="#eb6834", lw=2, label=f"route with scouting ({strategy.replace('_', ' ')})")
        ax.plot(*alone[0][::-1], "o", color="k", ms=9)
        ax.plot(*alone[-1][::-1], "*", color="k", ms=15)
        ax.set_title(f"{args.patch} patch, pair {pair}: scouting changed the route cost by {percent:+.2f} % of the best route's cost\n"
                     "true driving cost in grey (darker = costlier), true hazards red; dot = start, star = goal", fontsize=10)
        ax.set_xlabel("east (m)")
        ax.set_ylabel("south (m)")
        ax.legend(loc="best", fontsize=9)
        fig.colorbar(shade, ax=ax, shrink=0.6, label="true driving cost")
        fig.tight_layout()
        fig.savefig(out / f"{args.patch}_pair{pair:02d}.png", dpi=110)
        plt.close(fig)
        print(f"     wrote {out / f'{args.patch}_pair{pair:02d}.png'}")

if __name__ == "__main__":
    main()
