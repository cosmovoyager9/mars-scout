"""Run one mission from a config and save a top-down picture of it.

    python scripts/run_mission.py                  # landing patch from configs/default.yaml
    python scripts/run_mission.py --patch rough
"""

from __future__ import annotations

import argparse

import matplotlib

matplotlib.use("Agg")

from marsscout.belief import make_prior
from marsscout.config import load_config
from marsscout.plotting import plot_mission
from marsscout.sim import run_mission
from marsscout.terrain import from_config
from marsscout.traversability import traversability_maps


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--patch", choices=["landing", "rough"], help="override the DEM file in the config")
    args = parser.parse_args()

    cfg = load_config(args.config)
    if args.patch:
        cfg["terrain"]["dem_file"] = f"data/processed/jezero_{args.patch}.npz"
    name = args.patch or "default"

    truth = from_config(cfg["terrain"], cfg["seed"])
    _, truth_hazard = traversability_maps(truth, **cfg["traversability"])
    belief = make_prior(truth, cfg["prior"], cfg["traversability"], cfg["seed"])
    result = run_mission(truth, truth_hazard, belief, cfg["mission"], cfg["traversability"])

    print(f"reached goal: {result.reached_goal}, steps: {result.steps}, risk events: {result.risk_events}")
    out = f"results/mission_{name}.png"
    title = f"{name}: straight line, {result.steps} steps, {result.risk_events} risk events"
    plot_mission(truth, truth_hazard, belief, result, title).savefig(out, dpi=120)
    print(f"saved {out}")


if __name__ == "__main__":
    main()
