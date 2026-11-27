"""Plots of the benchmark: the change in route cost from scouting, with 95 % bootstrap intervals.

    python scripts/plot_benchmark.py

Reads results/benchmark/main and results/benchmark/sens_*; writes docs/figures/benchmark_main.png
and docs/figures/benchmark_sensitivity.png. The numbers are those of scripts/summarize_benchmark.py.
"""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import yaml
from summarize_benchmark import load_run, paired_stats

RESULTS = Path("results/benchmark")
FIGURES = Path("docs/figures")
STRATEGIES = {
    "fixed_lookahead": ("#2a78d6", "o", "fixed look-ahead"),
    "most_unseen": ("#eb6834", "s", "most unseen"),
}
CORRECTIONS = {"corrected": "map corrected", "uncorrected": "map uncorrected"}
INK, MUTED, GRID = "#1f1f1e", "#6b6a64", "#e4e3de"


def draw_rows(ax: plt.Axes, rows: list[tuple[str, dict, dict, str]]) -> None:
    """One labelled row per (label, missions, reference, correction): both strategies' difference against no
    helicopter."""
    for y, (label, missions, reference, correction) in enumerate(rows):
        for offset, (strategy, (colour, marker, name)) in zip((-0.16, 0.16), STRATEGIES.items()):
            stats = paired_stats(
                missions, next(iter(reference)), (strategy, correction), ("none", correction), reference
            )
            if stats is None:
                continue
            ax.errorbar(
                stats["mean"],
                y + offset,
                xerr=[[stats["mean"] - stats["low"]], [stats["high"] - stats["mean"]]],
                color=colour,
                marker=marker,
                ms=7,
                lw=2,
                capsize=3,
                label=name if y == 0 else None,
            )
    ax.axvline(0, color=MUTED, lw=1)
    ax.set_yticks(range(len(rows)), [row[0] for row in rows])
    ax.set_ylim(len(rows) - 0.5, -0.5)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(colors=MUTED, length=0, labelsize=9)
    for label in ax.get_yticklabels():
        label.set_color(INK)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(GRID)


def finish(fig: plt.Figure, axes: list[plt.Axes], title: str, path: Path) -> None:
    for ax in axes:
        ax.set_xlabel(
            "route cost against no helicopter (% of the reference route's cost)\n← cheaper with scouting | "
            "costlier →",
            color=MUTED,
            fontsize=9,
        )
    fig.legend(*axes[0].get_legend_handles_labels(), frameon=False, fontsize=9, ncol=2, loc="lower center")
    fig.suptitle(title, color=INK, fontsize=11, x=0.02, ha="left")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(path, dpi=160, facecolor="#fcfcfb")
    print(f"wrote {path}")


def plot_main() -> None:
    fig, ax = plt.subplots(figsize=(7.5, 4), facecolor="#fcfcfb")
    ax.set_facecolor("#fcfcfb")
    rows = []
    for patch in ("rough", "landing"):
        missions, reference = load_run(RESULTS / "main", [patch])
        rows += [
            (
                f"{patch} patch\n{name}"
                + ("  (primary)" if (patch, correction) == ("rough", "corrected") else ""),
                missions,
                reference,
                correction,
            )
            for correction, name in CORRECTIONS.items()
        ]
    draw_rows(ax, rows)
    finish(
        fig,
        [ax],
        "Main benchmark: 50 start/goal pairs per patch, mean paired difference, 95 % bootstrap interval",
        FIGURES / "benchmark_main.png",
    )


def plot_sensitivity() -> None:
    with open("configs/sensitivity.yaml", encoding="utf-8") as f:
        variants = list(yaml.safe_load(f))
    runs = [("baseline (CTX prior)", *load_run(RESULTS / "main", ["rough"], 15))]
    runs += [
        (f"{variant}  ({len(reference['rough'])} pairs)", missions, reference)
        for variant in variants
        if (RESULTS / f"sens_{variant}" / "missions.csv").exists()
        for missions, reference in [load_run(RESULTS / f"sens_{variant}")]
    ]
    fig, axes = plt.subplots(1, 2, figsize=(11, 6), sharey=True, sharex=True, facecolor="#fcfcfb")
    for ax, (correction, name) in zip(axes, CORRECTIONS.items()):
        ax.set_facecolor("#fcfcfb")
        draw_rows(ax, [(label, missions, reference, correction) for label, missions, reference in runs])
        ax.set_title(name, color=INK, fontsize=10, loc="left")
    finish(
        fig,
        list(axes),
        "Sensitivity runs: rough patch, first 15 pairs, one setting changed at a time (wider intervals than "
        "the main run)",
        FIGURES / "benchmark_sensitivity.png",
    )


if __name__ == "__main__":
    FIGURES.mkdir(parents=True, exist_ok=True)
    plot_main()
    plot_sensitivity()
