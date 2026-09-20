"""Legible inter-robot distance plots for all experimental setups.

One image is generated with seven vertically stacked subplots:
  1. r2 grouped
  2. r4 grouped
  3. r6 grouped
  4. r6 mixed
  5. r6 random
  6. r6 dynamic

Visual encoding:
- Color identifies the algorithm.
- Solid line identifies the mean across runs.
- Dotted line identifies the pointwise minimum across runs.
- Each subplot has an independent y-axis for legibility.
- No variance band is displayed.

Outputs:
    output/distance_over_time_all_scenarios.png
    output/distance_over_time_all_scenarios.csv
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

from logstats_common import (
    ALGO_ORDER,
    ALGO_SHORT,
    DEADLINE_SEC,
    OUT_DIR,
    discover_runs,
    fleet_min_distance,
    metrics_runs,
)

plt.rcParams.update({
    "font.size": 18,
    "axes.titlesize": 18,
    "axes.labelsize": 18,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.fontsize": 18,
    "figure.titlesize": 18,
})

SAFETY_DISTANCE = 0.4
GRID = np.arange(0.0, DEADLINE_SEC + 0.5, 1.0)
ALGO_COLORS = {
    "multi_chomp": "#0072B2",
    "rolling_chomp": "#D55E00",
}


def time_series_for_run(run):
    series = fleet_min_distance(run)
    if series is None or series.empty:
        return None

    elapsed = series["elapsed_sec"].to_numpy(dtype=float)
    values = np.maximum(series["min_distance"].to_numpy(dtype=float), 0.0)
    return np.interp(GRID, elapsed, values, left=values[0], right=values[-1])


def summarize(selected_runs):
    curves = [
        curve
        for run in selected_runs
        if (curve := time_series_for_run(run)) is not None
    ]
    if not curves:
        return None

    values = np.vstack(curves)
    return {
        "mean": values.mean(axis=0),
        "minimum": values.min(axis=0),
        "n": values.shape[0],
    }


def main():
    runs = discover_runs()
    metrics = metrics_runs(runs)
    if not metrics:
        raise SystemExit("No metrics runs found.")

    # Seven available comparison setups in one vertical column.
    specs = [
        {"panel": "r2 grouped", "fleet": "r2", "scenario": "grouped"},
        {"panel": "r4 grouped", "fleet": "r4", "scenario": "grouped"},
        {"panel": "r6 grouped", "fleet": "r6", "scenario": "grouped"},
        {"panel": "r6 mixed", "fleet": "r6", "scenario": "mixed"},
        {"panel": "r6 random", "fleet": "r6", "scenario": "random"},
        {"panel": "r6 dynamic", "fleet": "r6", "scenario": "dynamic"},
    ]

    # A true single-column layout. The height preserves the original 18 pt
    # text sizes without overlapping titles, axes, or the common legend.
    fig, axes = plt.subplots(
        nrows=len(specs),
        ncols=1,
        figsize=(20, 4.4 * len(specs)),
        sharex=True,
        sharey=False,
        squeeze=False,
    )
    axes = axes.ravel()
    tidy = []

    for ax, spec in zip(axes, specs):
        plotted = False
        ymax = 0.0

        for algo in ALGO_ORDER:
            selected = [
                run for run in metrics
                if run.algo == algo
                and run.fleet == spec["fleet"]
                and run.scenario == spec["scenario"]
            ]
            result = summarize(selected)
            if result is None:
                continue

            plotted = True
            color = ALGO_COLORS[algo]
            mean_label = f"{ALGO_SHORT[algo]} mean (n={result['n']})"
            min_label = f"{ALGO_SHORT[algo]} pointwise minimum (n={result['n']})"
            ymax = max(
                ymax,
                float(np.max(result["mean"])),
                float(np.max(result["minimum"])),
            )

            ax.plot(
                GRID,
                result["mean"],
                color=color,
                linestyle="-",
                linewidth=2.5,
                label=mean_label,
            )
            ax.plot(
                GRID,
                result["minimum"],
                color=color,
                linestyle=":",
                linewidth=1.8,
                label=min_label,
            )

            tidy.extend([
                pd.DataFrame({
                    "panel": spec["panel"],
                    "fleet": spec["fleet"],
                    "scenario": spec["scenario"],
                    "algorithm": algo,
                    "statistic": "mean",
                    "elapsed_sec": GRID,
                    "distance_m": result["mean"],
                    "n_runs": result["n"],
                }),
                pd.DataFrame({
                    "panel": spec["panel"],
                    "fleet": spec["fleet"],
                    "scenario": spec["scenario"],
                    "algorithm": algo,
                    "statistic": "pointwise_minimum",
                    "elapsed_sec": GRID,
                    "distance_m": result["minimum"],
                    "n_runs": result["n"],
                }),
            ])

        ax.axhline(
            SAFETY_DISTANCE,
            color="#C00000",
            linestyle="--",
            linewidth=1.2,
        )
        ax.axvline(
            DEADLINE_SEC,
            color="#666666",
            linestyle=":",
            linewidth=1.1,
        )
        ax.set_title(spec["panel"])
        ax.set_ylabel("Inter-robot distance [m]")
        ax.grid(True, alpha=0.22)
        ax.spines[["top", "right"]].set_visible(False)

        # Independent limits ensure large r2 distances never flatten the
        # smaller r4/r6 curves. A physical distance is never plotted below 0.
        if plotted:
            upper = max(ymax * 1.08, SAFETY_DISTANCE * 1.15, 0.1)
            ax.set_ylim(0.0, upper)

    # Every subplot receives its own x-axis label because the panels must be
    # individually readable if cropped for the manuscript.
    for ax in axes:
        ax.set_xlabel("Elapsed time [s]")

    legend_handles = [
        Line2D(
            [0], [0],
            color=ALGO_COLORS[algo],
            linestyle="-",
            linewidth=2.5,
            label=ALGO_SHORT[algo],
        )
        for algo in ALGO_ORDER
    ]
    legend_handles += [
        Line2D(
            [0], [0],
            color="#333333",
            linestyle="-",
            linewidth=2.5,
            label="mean",
        ),
        Line2D(
            [0], [0],
            color="#333333",
            linestyle=":",
            linewidth=1.8,
            label="pointwise minimum",
        ),
        Line2D(
            [0], [0],
            color="#C00000",
            linestyle="--",
            linewidth=1.2,
            label=f"safety threshold ({SAFETY_DISTANCE} m)",
        ),
        Line2D(
            [0], [0],
            color="#666666",
            linestyle=":",
            linewidth=1.1,
            label=f"deadline ({DEADLINE_SEC:.0f} s)",
        ),
    ]
    fig.legend(
        handles=legend_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.002),
        ncol=3,
        frameon=False,
        fontsize=18,
    )
    fig.suptitle("Inter-robot distance over time", y=0.999)
    fig.tight_layout(rect=(0, 0.045, 1, 0.993))

    OUT_DIR.mkdir(exist_ok=True)
    out_png = OUT_DIR / "distance_over_time_all_scenarios.png"
    out_csv = OUT_DIR / "distance_over_time_all_scenarios.csv"
    fig.savefig(out_png, dpi=600, bbox_inches="tight")
    plt.close(fig)

    if tidy:
        pd.concat(tidy, ignore_index=True).to_csv(out_csv, index=False)
    print(f"saved {out_png}")
    print(f"saved {out_csv}")


if __name__ == "__main__":
    main()
