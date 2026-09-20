"""Legible inter-robot distance plots.

Visual encoding:
- Each fleet/scenario is plotted in its own subplot.
- Color identifies the algorithm.
- Solid line identifies the mean.
- Dotted line identifies the pointwise minimum.
- Each subplot has an independent y-axis for legibility.
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

plt.rcParams.update({
    "font.size": 18,
    "axes.titlesize": 18,
    "axes.labelsize": 18,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.fontsize": 18,
    "figure.titlesize": 18,
})

from logstats_common import (
    ALGO_ORDER,
    ALGO_SHORT,
    DEADLINE_SEC,
    OUT_DIR,
    discover_runs,
    fleet_min_distance,
    metrics_runs,
)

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


def summarize(selected):
    curves = [curve for run in selected if (curve := time_series_for_run(run)) is not None]
    if not curves:
        return None
    arr = np.vstack(curves)
    return {
        "mean": arr.mean(axis=0),
        "minimum": arr.min(axis=0),
        "n": arr.shape[0],
    }


def plot_panel(metrics, specs, title, csv_name, png_name):
    ncols = 1 if len(specs) <= 3 else 2
    nrows = int(np.ceil(len(specs) / ncols))
    fig, axes = plt.subplots(
        nrows, ncols,
        figsize=(13, 4.4 * nrows),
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
            label = f"{ALGO_SHORT[algo]} (n={result['n']})"
            ymax = max(ymax, float(np.max(result["mean"])), float(np.max(result["minimum"])))

            ax.plot(
                GRID, result["mean"],
                color=color, linestyle="-", linewidth=2.5,
                label=label,
            )
            ax.plot(
                GRID, result["minimum"],
                color=color, linestyle=":", linewidth=1.8,
                label=f"{ALGO_SHORT[algo]} minimum",
            )

            tidy.extend([
                pd.DataFrame({
                    "panel": spec["panel"],
                    "algorithm": algo,
                    "statistic": "mean",
                    "elapsed_sec": GRID,
                    "distance_m": result["mean"],
                    "n_runs": result["n"],
                }),
                pd.DataFrame({
                    "panel": spec["panel"],
                    "algorithm": algo,
                    "statistic": "pointwise_minimum",
                    "elapsed_sec": GRID,
                    "distance_m": result["minimum"],
                    "n_runs": result["n"],
                }),
            ])

        ax.axhline(
            SAFETY_DISTANCE, color="#C00000", linestyle="--",
            linewidth=1.2, label=f"safety threshold ({SAFETY_DISTANCE} m)",
        )
        ax.axvline(
            DEADLINE_SEC, color="#666666", linestyle=":", linewidth=1.1,
        )
        ax.set_title(spec["panel"])
        ax.set_xlabel("Elapsed time [s]")
        ax.set_ylabel("Inter-robot distance [m]")
        ax.grid(True, alpha=0.22)
        ax.spines[["top", "right"]].set_visible(False)

        # Independent limits prevent a high-distance panel from compressing
        # the curves in a low-distance panel.
        if plotted:
            upper = max(ymax * 1.08, SAFETY_DISTANCE * 1.15, 0.1)
            ax.set_ylim(0.0, upper)

    for ax in axes[len(specs):]:
        ax.remove()

    legend_handles = [
        Line2D([0], [0], color=ALGO_COLORS[algo], linestyle="-", linewidth=2.5,
               label=ALGO_SHORT[algo])
        for algo in ALGO_ORDER
    ]
    legend_handles += [
        Line2D([0], [0], color="#333333", linestyle="-", linewidth=2.5,
               label="mean"),
        Line2D([0], [0], color="#333333", linestyle=":", linewidth=1.8,
               label="pointwise minimum"),
        Line2D([0], [0], color="#C00000", linestyle="--", linewidth=1.2,
               label=f"safety threshold ({SAFETY_DISTANCE} m)"),
    ]
    fig.legend(
        handles=legend_handles,
        loc="lower center", bbox_to_anchor=(0.5, 0.005),
        ncol=5, frameon=False, fontsize=18,
    )
    fig.suptitle(title, y=0.995)
    fig.tight_layout(rect=(0, 0.10, 1, 0.97))

    OUT_DIR.mkdir(exist_ok=True)
    fig.savefig(OUT_DIR / png_name, dpi=600, bbox_inches="tight")
    plt.close(fig)
    if tidy:
        pd.concat(tidy, ignore_index=True).to_csv(OUT_DIR / csv_name, index=False)
    print(f"saved {OUT_DIR / png_name}")


runs = discover_runs()
metrics = metrics_runs(runs)

fleet_specs = [
    {
        "panel": f"{fleet} grouped",
        "fleet": fleet,
        "scenario": "grouped",
    }
    for fleet in ("r2", "r4", "r6")
]
plot_panel(
    metrics,
    fleet_specs,
    "Inter-robot distance over time: grouped fleets",
    "distance_over_time_fleets_legible.csv",
    "distance_over_time_fleets_legible.png",
)

scenario_specs = [
    {
        "panel": f"r6 {scenario}",
        "fleet": "r6",
        "scenario": scenario,
    }
    for scenario in ("grouped", "mixed", "random", "dynamic")
]
plot_panel(
    metrics,
    scenario_specs,
    "Inter-robot distance over time: r6 scenarios",
    "distance_over_time_r6_scenarios_legible.csv",
    "distance_over_time_r6_scenarios_legible.png",
)
