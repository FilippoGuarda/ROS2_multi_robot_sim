"""Completed-task trajectories in a one-column, two-row manuscript figure.

The implementation follows the distance-over-time plotting conventions:
- common one-second time grid;
- aggregation across runs at every grid point;
- asymmetric, empirical pointwise quantile spreads;
- one-column, two-row layout;
- vector PDF output plus a high-resolution PNG output.

Because task completions are discrete events, the per-run curves are first
represented as cumulative counts and then averaged over runs on the common
grid. The resulting mean/median trajectories are continuous-looking while
preserving the underlying event timing.
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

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
    "font.size": 18,
    "axes.titlesize": 18,
    "axes.labelsize": 18,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.fontsize": 16,
    "figure.titlesize": 18,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})

GRID = np.arange(0.0, DEADLINE_SEC + 0.5, 1.0)
LINE_STYLE = {"multi_chomp": "--", "rolling_chomp": "-"}
SCENARIO_COLORS = {
    "grouped": "#009E73",
    "mixed": "#D55E00",
    "random": "#CC79A7",
    "dynamic": "#56B4E9",
}


def run_completion_curve(run):
    series = completed_series(run)
    if series is None:
        return None
    elapsed, completed = series
    return completed_curve(elapsed, completed, GRID)


def summarise_runs(runs):
    curves = [
        curve for run in runs
        if (curve := run_completion_curve(run)) is not None
    ]
    if not curves:
        return None

    values = np.vstack(curves)
    q025, q25, mean, q75, q975 = np.quantile(
        values, [0.025, 0.25, 0.50, 0.75, 0.975], axis=0
    )
    return {
        "mean": values.mean(axis=0),
        "q025": q025,
        "q25": q25,
        "q75": q75,
        "q975": q975,
        "n": values.shape[0],
    }


def add_trajectory(ax, result, algo, color, label):
    ax.fill_between(
        GRID, result["q025"], result["q975"],
        color=color, alpha=0.10, linewidth=0, zorder=1,
    )
    ax.fill_between(
        GRID, result["q25"], result["q75"],
        color=color, alpha=0.20, linewidth=0, zorder=2,
    )
    ax.plot(
        GRID, result["mean"], color=color,
        linestyle=LINE_STYLE[algo], linewidth=2.4,
        label=label, zorder=3,
    )


def add_data_rows(rows, panel, fleet, scenario, algo, result):
    rows.append(pd.DataFrame({
        "panel": panel,
        "fleet": fleet,
        "scenario": scenario,
        "algorithm": algo,
        "elapsed_sec": GRID,
        "mean_completed_tasks": result["mean"],
        "q025_completed_tasks": result["q025"],
        "q25_completed_tasks": result["q25"],
        "q75_completed_tasks": result["q75"],
        "q975_completed_tasks": result["q975"],
        "lower_spread_95_tasks": result["mean"] - result["q025"],
        "upper_spread_95_tasks": result["q975"] - result["mean"],
        "lower_spread_50_tasks": result["mean"] - result["q25"],
        "upper_spread_50_tasks": result["q75"] - result["mean"],
        "n_runs": result["n"],
    }))


def draw_panel(ax, panel_name, specs, runs, color_key):
    rows = []
    ymax = 0.0
    for spec in specs:
        for algo in ALGO_ORDER:
            selected = [
                run for run in runs
                if run.algo == algo
                and run.fleet == spec["fleet"]
                and run.scenario == spec["scenario"]
            ]
            result = summarise_runs(selected)
            if result is None:
                continue

            color = color_key[spec["color_key"]]
            label = f"{ALGO_SHORT[algo]} {spec['label']} (n={result['n']})"
            add_trajectory(ax, result, algo, color, label)
            add_data_rows(
                rows, panel_name, spec["fleet"], spec["scenario"], algo, result
            )
            ymax = max(ymax, float(result["q975"].max()))

    ax.axvline(DEADLINE_SEC, color="#666666", linestyle=":", linewidth=1.1)
    ax.set_title(panel_name)
    ax.set_xlabel("Elapsed time [s]")
    ax.set_ylabel("Completed tasks")
    ax.set_xlim(0.0, DEADLINE_SEC)
    ax.set_ylim(0.0, max(1.0, np.ceil(ymax) + 0.7))
    ax.grid(True, alpha=0.22)
    ax.spines[["top", "right"]].set_visible(False)
    return rows


def main():
    runs = alloc_runs(discover_runs())
    if not runs:
        raise SystemExit("No task-allocation runs found.")
    OUT_DIR.mkdir(exist_ok=True)

    fig, axes = plt.subplots(
        nrows=2,
        ncols=1,
        figsize=(14, 12),
        sharex=True,
        sharey=False,
        squeeze=False,
    )
    axes = axes.ravel()

    grouped_specs = [
        {
            "label": fleet,
            "fleet": fleet,
            "scenario": "grouped",
            "color_key": fleet,
        }
        for fleet in FLEET_ORDER
        if any(run.fleet == fleet and run.scenario == "grouped" for run in runs)
    ]
    rows = draw_panel(
        axes[0],
        "(a) Grouped scenario: r2/r4/r6",
        grouped_specs,
        runs,
        FLEET_COLOR,
    )

    r6_scenarios = ["grouped", "mixed", "random", "dynamic"]
    r6_specs = [
        {
            "label": scenario,
            "fleet": "r6",
            "scenario": scenario,
            "color_key": scenario,
        }
        for scenario in r6_scenarios
        if any(run.fleet == "r6" and run.scenario == scenario for run in runs)
    ]
    rows.extend(draw_panel(
        axes[1], "(b) r6 scenarios", r6_specs, runs, SCENARIO_COLORS
    ))

    legend_handles = [
        Line2D([0], [0], color="#333333", linestyle="--", linewidth=2.4,
               label="batch multi-CHOMP"),
        Line2D([0], [0], color="#333333", linestyle="-", linewidth=2.4,
               label="rolling CHOMP"),
        Patch(facecolor="#666666", alpha=0.20,
              label="central 50% spread (Q25-Q75)"),
        Patch(facecolor="#666666", alpha=0.10,
              label="central 95% spread (Q2.5-Q97.5)"),
        Line2D([0], [0], color="#666666", linestyle=":", linewidth=1.1,
               label=f"deadline ({DEADLINE_SEC:.0f} s)"),
    ]
    legend_handles += [
        Line2D([0], [0], color=FLEET_COLOR[fleet], linewidth=3.0,
               label=f"fleet {fleet}")
        for fleet in FLEET_ORDER
        if any(spec["fleet"] == fleet for spec in grouped_specs)
    ]
    legend_handles += [
        Line2D([0], [0], color=SCENARIO_COLORS[scenario], linewidth=3.0,
               label=f"r6 {scenario}")
        for scenario in [spec["scenario"] for spec in r6_specs]
    ]

    fig.legend(
        handles=legend_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.002),
        ncol=3,
        frameon=False,
        fontsize=16,
    )
    fig.suptitle(
        "Completed tasks over time with asymmetric quantile spreads", y=0.998
    )
    fig.tight_layout(rect=(0, 0.10, 1, 0.97))


    out_png = OUT_DIR / "completed_tasks_over_time_full.png"
    out_csv = OUT_DIR / "completed_tasks_over_time_full.csv"
    fig.savefig(out_png, dpi=600, bbox_inches="tight")
    plt.close(fig)

    if rows:
        pd.concat(rows, ignore_index=True).to_csv(out_csv, index=False)
    print(f"saved {out_png}")
    print(f"saved {out_csv}")


if __name__ == "__main__":
    main()
