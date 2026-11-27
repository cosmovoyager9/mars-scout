"""Run one mission from a config and save a top-down picture of it.

python scripts/run_mission.py                  # the patch named in configs/default.yaml (landing)
python scripts/run_mission.py --patch rough --strategy most_unseen --map-correction corrected
"""

from __future__ import annotations

import argparse

import matplotlib
import numpy as np

matplotlib.use("Agg")

from marsscout.belief import Truth, prior_from_config
from marsscout.config import load_config
from marsscout.planners import track_cost
from marsscout.plotting import plot_mission
from marsscout.sim import run_mission
from marsscout.terrain import from_config


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--patch", choices=["landing", "rough", "rugged"], help="override the config's patch")
    parser.add_argument("--prior", choices=["ctx", "simulated"], help="override prior.source")
    parser.add_argument(
        "--strategy", choices=["none", "fixed_lookahead", "most_unseen"], help="override scouting.strategy"
    )
    parser.add_argument(
        "--map-correction", choices=["uncorrected", "corrected"], help="override mission.map_correction"
    )
    parser.add_argument("--out", help="picture file (default results/mission_<patch>.png)")
    args = parser.parse_args()

    cfg = load_config(args.config, args.patch)
    overrides = {
        ("prior", "source"): args.prior,
        ("scouting", "strategy"): args.strategy,
        ("mission", "map_correction"): args.map_correction,
    }
    for (section, key), value in overrides.items():
        if value is not None:
            cfg[section][key] = value
    name = cfg["patch"]

    terrain = from_config(cfg["terrain"])
    truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
    belief = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"])
    result = run_mission(truth, belief, cfg)
    hazard_entries = sum(bool(truth.contact[cell]) for cell in result.path[1:])

    print(
        f"reached goal: {result.reached_goal}, steps: {result.steps}, hazard entries: {hazard_entries}, "
        f"true path cost: {track_cost(truth.ground, np.array(result.track)):.1f}, "
        f"replans: {result.replans}, planning time: {result.planning_s:.1f} s, "
        f"flights: {len(result.flights)}, flown: {result.flown_m:.0f} m, bias updates: {result.bias_updates}"
    )
    out = args.out or f"results/mission_{name}.png"
    title = (
        f"{name}, scouting {cfg['scouting']['strategy']}, map {cfg['mission']['map_correction']}: "
        f"{result.steps} steps, "
        f"{len(result.flights)} flights, {hazard_entries} hazard entries"
    )
    plot_mission(truth, belief, result, title).savefig(out, dpi=120)
    print(f"saved {out}")


if __name__ == "__main__":
    main()
