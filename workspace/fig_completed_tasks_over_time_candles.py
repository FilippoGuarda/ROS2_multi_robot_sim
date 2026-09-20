"""Completed-task progress with nonparametric candle-style distributions.

One image with two vertically stacked panels:
  - grouped fleet sizes (r2/r4/r6),
  - r6 grouped/mixed/random/dynamic scenarios.

Color matches the previous confidence-interval figure:
  - top panel: color identifies fleet size;
  - bottom panel: color identifies r6 scenario.
  - dashed line identifies batch multi-CHOMP (original);
  - solid line identifies rolling CHOMP (ours).

For each curve, the line is the median, thick vertical candle bodies are Q1--Q3,
and thin whiskers are the observed min--max range across experimental runs.
"""
from __future__ import annotations

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from scipy import stats

from logstats_common import (
    ALGO_ORDER,
    ALGO_SHORT,
    DEADLINE_SEC,
    FLEET_COLOR,
    FLEET_ORDER,
    OUT_DIR,
    alloc_runs,
    completed_curve,
    completed_series,
    discover_runs,
)

plt.rcParams.update({
    "font.size": 14,
    "axes.titlesize": 16,
    "axes.labelsize": 15,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.fontsize": 11,
    "figure.titlesize": 18,
})

GRID = np.arange(0.0, DEADLINE_SEC + 0.5, 1.0)
CANDLE_STEP_SEC = 15
CANDLE_GRID = np.arange(0.0, DEADLINE_SEC + 0.5, CANDLE_STEP_SEC)
SCENARIO_COLORS = {
    "grouped": "#009E73",
    "mixed": "#D55E00",
    "random": "#CC79A7",
    "dynamic": "#56B4E9",
}


def task_curve_for_run(run):
    completed = completed_series(run)
    if completed is None:
        return None
    elapsed, counts = completed
    return completed_curve(elapsed, counts, GRID)


def summarize(runs, fleet, scenario, algo):
    curves = []
    for run in runs:
        if run.fleet != fleet or run.scenario != scenario or run.algo != algo:
            continue
        curve = task_curve_for_run(run)
        if curve is not None:
            curves.append(curve)
    if not curves:
        return None

    values = np.vstack(curves)
    return {
        "median": np.median(values, axis=0),
        "q1": np.quantile(values, 0.25, axis=0),
        "q3": np.quantile(values, 0.75, axis=0),
        "minimum": values.min(axis=0),
        "maximum": values.max(axis=0),
        "n_runs": values.shape[0],
    }


def draw_candles(ax, stats, color, offset):
    indices = np.searchsorted(GRID, CANDLE_GRID)
    indices = np.clip(indices, 0, len(GRID) - 1)
    x = CANDLE_GRID + offset

    q1 = stats["q1"][indices]
    q3 = stats["q3"][indices]
    low = stats["minimum"][indices]
    high = stats["maximum"][indices]
    median = stats["median"][indices]

    ax.vlines(x, low, high, color=color, alpha=0.28, linewidth=1.1, zorder=1)
    ax.vlines(x, q1, q3, color=color, alpha=0.72, linewidth=4.2, zorder=2)
    ax.hlines(median, x - 1.9, x + 1.9, color=color, linewidth=1.5, zorder=3)


def draw_panel(ax, runs, specs, title, color_map, rows):
    ymax = 0.0
    for spec in specs:
        color = color_map[spec["color_key"]]
        for algo in ALGO_ORDER:
            stats = summarize(runs, spec["fleet"], spec["scenario"], algo)
            if stats is None:
                continue

            style = "--" if algo == "multi_chomp" else "-"
            offset = -1.7 if algo == "multi_chomp" else 1.7
            ax.plot(
                GRID,
                stats["median"],
                color=color,
                linestyle=style,
                linewidth=2.15,
                zorder=4,
            )
            draw_candles(ax, stats, color, offset)
            ymax = max(ymax, float(stats["maximum"].max()))

            rows.append(pd.DataFrame({
                "panel": title,
                "fleet": spec["fleet"],
                "scenario": spec["scenario"],
                "algorithm": algo,
                "elapsed_sec": GRID,
                "median_completed_tasks": stats["median"],
                "q1_completed_tasks": stats["q1"],
                "q3_completed_tasks": stats["q3"],
                "minimum_completed_tasks": stats["minimum"],
                "maximum_completed_tasks": stats["maximum"],
                "n_runs": stats["n_runs"],
            }))

    ax.axvline(DEADLINE_SEC, color="#666666", linestyle=":", linewidth=1.2)
    ax.set_title(title)
    ax.set_ylabel("Completed tasks")
    ax.set_xlim(0.0, DEADLINE_SEC)
    ax.set_ylim(0.0, max(1.0, ymax * 1.08))
    ax.grid(True, alpha=0.22)
    ax.spines[["top", "right"]].set_visible(False)


def main():
    runs = alloc_runs(discover_runs())
    if not runs:
        raise SystemExit("No task-allocation logs found.")

    # Exact color logic used in the previous two-panel CI figure.
    grouped_specs = [
        {"fleet": fleet, "scenario": "grouped", "color_key": fleet}
        for fleet in FLEET_ORDER
        if any(r.fleet == fleet and r.scenario == "grouped" for r in runs)
    ]
    r6_specs = [
        {"fleet": "r6", "scenario": scenario, "color_key": scenario}
        for scenario in ("grouped", "mixed", "random", "dynamic")
        if any(r.fleet == "r6" and r.scenario == scenario for r in runs)
    ]

    fig, axes = plt.subplots(2, 1, figsize=(12.5, 12.5), sharex=True)
    rows = []
    draw_panel(
        axes[0],
        runs,
        grouped_specs,
        "Grouped fleet sizes (r2/r4/r6)",
        FLEET_COLOR,
        rows,
    )
    draw_panel(
        axes[1],
        runs,
        r6_specs,
        "r6 scenarios (grouped/mixed/random/dynamic)",
        SCENARIO_COLORS,
        rows,
    )
    axes[1].set_xlabel("Elapsed time [s]")

    # Compact global legend: color semantics match the previous file.
    legend_handles = [
        Line2D([0], [0], color="#333333", linestyle="--", linewidth=2.2,
               label="batch multi-CHOMP (original)"),
        Line2D([0], [0], color="#333333", linestyle="-", linewidth=2.2,
               label="rolling CHOMP (ours)"),
        Line2D([0], [0], color="#333333", linewidth=4.2, alpha=0.72,
               label="candle body: Q1--Q3"),
        Line2D([0], [0], color="#333333", linewidth=1.1, alpha=0.28,
               label="candle wick: min--max"),
        Line2D([0], [0], color="#666666", linestyle=":", linewidth=1.2,
               label=f"deadline ({DEADLINE_SEC:.0f} s)"),
    ]
    legend_handles += [
        Line2D([0], [0], color=FLEET_COLOR[fleet], linewidth=3,
               label=f"top-panel fleet: {fleet}")
        for fleet in [spec["color_key"] for spec in grouped_specs]
    ]
    legend_handles += [
        Line2D([0], [0], color=SCENARIO_COLORS[scenario], linewidth=3,
               label=f"bottom-panel scenario: {scenario}")
        for scenario in [spec["color_key"] for spec in r6_specs]
    ]
    fig.legend(
        handles=legend_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.005),
        ncol=3,
        frameon=False,
        fontsize=11,
    )
    fig.suptitle(
        "Completed tasks over time: empirical distribution across runs\n"
        f"(candle statistics sampled every {CANDLE_STEP_SEC} s)",
        y=0.995,
    )
    fig.tight_layout(rect=(0.0, 0.11, 1.0, 0.955))

    OUT_DIR.mkdir(exist_ok=True)
    out_png = OUT_DIR / "completed_tasks_over_time_candles.png"
    out_csv = OUT_DIR / "completed_tasks_over_time_candles.csv"
    fig.savefig(out_png, dpi=300, bbox_inches="tight")
    plt.close(fig)
    if rows:
        pd.concat(rows, ignore_index=True).to_csv(out_csv, index=False)
    print(f"saved {out_png}")
    print(f"saved {out_csv}")


if __name__ == "__main__":
    main()
