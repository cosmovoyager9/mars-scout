"""Experiment 2 by its plan in docs/ANALYSIS_PLAN.md: does scouting pay off more when the rover sees less far?

Per sensing radius (15 m = the main run, 10 m, 6 m): the paired route-cost difference of each scouting
strategy against no helicopter, as in the main benchmark; failures and hazard entries; and the planned
test, per pair (benefit at the shortest radius) - (benefit at 15 m). The shortest radius was 5 m in the
plan; 6 m replaced it because a rover of this size cannot check its next step with less than 5.66 m.
Writes docs/figures/experiment2_radius.png.

    scripts/run_experiment2.sh
    python scripts/analyze_experiment2.py | tee results/benchmark/experiment2.txt
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from summarize_benchmark import PATCHES, load_run, paired_stats, usable

from marsscout.metrics import paired_bootstrap

RESULTS = Path("results/benchmark")
RUNS = {15: "main", 10: "exp2_sensor_10", 6: "exp2_sensor_6"}  # sensing radius (m) -> run folder
NEAR = min(RUNS)  # the shortest radius: the planned test compares it with 15 m
STRATEGIES = {
    "fixed_lookahead": ("#2a78d6", "o", "fixed look-ahead"),
    "most_unseen": ("#eb6834", "s", "most unseen"),
}
CORRECTIONS = {"corrected": "map corrected", "uncorrected": "map uncorrected"}
INK, MUTED, GRID, PAPER = "#1f1f1e", "#6b6a64", "#e4e3de", "#fcfcfb"


def benefit(missions: dict, reference: dict, patch: str, strategy: str, correction: str) -> dict[int, float]:
    """Per usable pair: route cost with the strategy minus without a helicopter, in % of the reference route's
    cost."""
    with_scout, alone = missions[patch, strategy, correction], missions[patch, "none", correction]
    return {
        i: 100 * (float(with_scout[i]["true_cost"]) - float(alone[i]["true_cost"])) / reference[patch][i]
        for i in sorted(with_scout)
        if usable(with_scout[i]) and usable(alone[i])
    }


def main() -> None:
    runs = {radius: load_run(RESULTS / name) for radius, name in RUNS.items()}
    assert all(reference == runs[15][1] for _, reference in runs.values()), (
        "every radius must use the same pairs and reference routes"
    )

    fig, axes = plt.subplots(len(PATCHES), 2, figsize=(10, 10), sharex=True, sharey=True, facecolor=PAPER)
    for row, patch in enumerate(PATCHES):
        for col, (correction, correction_name) in enumerate(CORRECTIONS.items()):
            primary = " (PRIMARY)" if (patch, correction) == ("rough", "corrected") else " (secondary)"
            print(
                f"\n== {patch} patch, {correction_name}{primary}: route cost against no helicopter, per "
                "sensing radius"
            )
            ax = axes[row, col]
            for offset, (strategy, (colour, marker, name)) in zip((-0.15, 0.15), STRATEGIES.items()):
                stats = {
                    radius: paired_stats(
                        missions, patch, (strategy, correction), ("none", correction), reference
                    )
                    for radius, (missions, reference) in runs.items()
                }
                for radius, s in stats.items():
                    print(
                        f"  {radius:2d} m  {strategy:18s}: {s['mean']:+.2f} % [{s['low']:+.2f}, "
                        f"{s['high']:+.2f}]; {s['used']} pairs used, {s['left_out']} left out"
                    )
                means = np.array([stats[radius]["mean"] for radius in RUNS])
                ax.errorbar(
                    np.array(list(RUNS)) + offset,
                    means,
                    color=colour,
                    marker=marker,
                    ms=6,
                    lw=1.5,
                    capsize=3,
                    label=name,
                    yerr=[means - [stats[r]["low"] for r in RUNS], [stats[r]["high"] for r in RUNS] - means],
                )
            for strategy in STRATEGIES:
                near, far = (benefit(*runs[radius], patch, strategy, correction) for radius in (NEAR, 15))
                both = sorted(set(near) & set(far))
                mean, low, high = paired_bootstrap(np.array([near[i] - far[i] for i in both]))
                print(
                    f"  {NEAR} m minus 15 m, {strategy:18s}: {mean:+.2f} % [{low:+.2f}, {high:+.2f}], "
                    f"{len(both)} pairs (below 0 = more benefit at {NEAR} m)"
                )
            for radius, (missions, _) in runs.items():
                counts = []
                for strategy in ("none", *STRATEGIES):
                    rows = missions[patch, strategy, correction].values()
                    failed = sum(row["failed"] == "True" for row in rows)
                    contact = sum(row["hazard_entries"] != "0" for row in rows)
                    backed_out = sum(row["back_out_steps"] != "0" for row in rows)
                    counts.append(f"{strategy} {failed} / {contact} / {backed_out}")
                print(
                    f"  {radius:2d} m  missions failed / with a hazard under the body / that backed out: "
                    f"{', '.join(counts)}"
                )
            ax.axhline(0, color=MUTED, lw=1)
            ax.set_title(
                f"{patch} patch, {correction_name}" + (" (primary)" if primary == " (PRIMARY)" else ""),
                color=INK,
                fontsize=10,
                loc="left",
            )
            ax.set_facecolor(PAPER)
            ax.set_xticks(list(RUNS))
            ax.grid(axis="y", color=GRID, lw=0.8)
            ax.set_axisbelow(True)
            ax.tick_params(colors=MUTED, length=0, labelsize=9)
            for side in ("top", "right", "left"):
                ax.spines[side].set_visible(False)
            ax.spines["bottom"].set_color(GRID)
    for ax in axes[-1]:
        ax.set_xlabel("rover's own sensing radius (m)", color=MUTED, fontsize=9)
    for ax in axes[len(PATCHES) // 2 : len(PATCHES) // 2 + 1, 0]:
        ax.set_ylabel(
            "route cost against no helicopter\n(% of reference route's cost; below 0 = cheaper)",
            color=MUTED,
            fontsize=9,
        )
    fig.legend(*axes[0, 0].get_legend_handles_labels(), frameon=False, fontsize=9, ncol=2, loc="lower center")
    fig.suptitle(
        "Experiment 2: benefit of scouting against the rover's sensing radius (50 pairs per patch, mean "
        "paired difference, 95 % bootstrap interval)",
        color=INK,
        fontsize=10,
        x=0.02,
        ha="left",
    )
    fig.tight_layout(rect=(0, 0.04, 1, 0.98))
    fig.savefig("docs/figures/experiment2_radius.png", dpi=160, facecolor=PAPER)
    print("\nwrote docs/figures/experiment2_radius.png")


if __name__ == "__main__":
    main()
