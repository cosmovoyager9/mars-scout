"""Run one mission from a config and save a top-down picture of it.

    python scripts/run_mission.py                  # landing patch from configs/default.yaml
    python scripts/run_mission.py --patch rough --replan-cost-rise 5
"""

from __future__ import annotations

import argparse

import matplotlib

matplotlib.use("Agg")

from marsscout.belief import Truth, make_prior
from marsscout.config import load_config
from marsscout.planners import path_cost
from marsscout.plotting import plot_mission
from marsscout.sim import run_mission
from marsscout.terrain import from_config


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--patch", choices=["landing", "rough"], help="override the DEM file in the config")
    parser.add_argument("--planner", choices=["astar", "dstar_lite"], help="override mission.planner")
    parser.add_argument("--replan-cost-rise", type=float, help="override mission.replan_cost_rise (inf: only when blocked)")
    parser.add_argument("--out", help="picture file (default results/mission_<patch>.png)")
    args = parser.parse_args()

    cfg = load_config(args.config)
    if args.patch:
        cfg["terrain"]["dem_file"] = f"data/processed/jezero_{args.patch}.npz"
    if args.replan_cost_rise is not None:
        cfg["mission"]["replan_cost_rise"] = args.replan_cost_rise
    if args.planner:
        cfg["mission"]["planner"] = args.planner
    name = args.patch or "default"

    terrain = from_config(cfg["terrain"], cfg["seed"])
    truth = Truth.from_terrain(terrain, cfg["traversability"])
    belief = make_prior(terrain, cfg["prior"], cfg["traversability"], cfg["seed"])
    result = run_mission(truth, belief, cfg["mission"])

    print(f"reached goal: {result.reached_goal}, steps: {result.steps}, risk events: {result.risk_events}, "
          f"true path cost: {path_cost(truth.cost, result.path):.1f}, "
          f"replans: {result.replans}, planning time: {result.planning_s:.1f} s")
    out = args.out or f"results/mission_{name}.png"
    title = f"{name}: {cfg['mission']['planner']} with replanning; {result.steps} steps, {result.replans} replans, {result.risk_events} risk events"
    plot_mission(truth, belief, result, title).savefig(out, dpi=120)
    print(f"saved {out}")


if __name__ == "__main__":
    main()
