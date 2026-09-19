"""Completed tasks over time with mean and 95% confidence band across seeds.

Addresses reviewer comments on variance / confidence information for the
task-completion results (previously a single representative run).

Outputs one PNG + one CSV per scenario group (one graph per file):
    output/completed_tasks_over_time_ci_grouped.png   (r2/r4/r6 grouped)
    output/completed_tasks_over_time_ci_grouped.csv
    output/completed_tasks_over_time_ci_r6_scenarios.png (r6 grouped/mixed/random)
    output/completed_tasks_over_time_ci_r6_scenarios.csv
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import stats

plt.rcParams.update({
    "font.size": 14,
    "axes.titlesize": 16,
    "axes.labelsize": 14,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.fontsize": 12,
    "figure.titlesize": 18,
})

from logstats_common import (
    ALGO_ORDER,
    ALGO_SHORT,
    DEADLINE_SEC,
    FLEET_COLOR,
    FLEET_ORDER,
    OUT_DIR,
    SCENARIO_ORDER,
    alloc_runs,
    completed_curve,
    completed_series,
    discover_runs,
)

runs = alloc_runs(discover_runs())
OUT_DIR.mkdir(exist_ok=True)

grid = np.arange(0.0, DEADLINE_SEC + 0.5, 1.0)

# --- Panel A: r2/r4/r6 grouped ---
fig, ax = plt.subplots(figsize=(10, 6))
tidy = []
fleets = [f for f in FLEET_ORDER if any(r.fleet == f and r.scenario == "grouped" for r in runs)]
for fleet in fleets:
    for algo in ALGO_ORDER:
        curves = []
        for r in runs:
            if r.fleet != fleet or r.algo != algo or r.scenario != "grouped":
                continue
            ec = completed_series(r)
            if ec is None:
                continue
            curves.append(completed_curve(ec[0], ec[1], grid))
        if not curves:
            continue
        arr = np.vstack(curves)
        n = arr.shape[0]
        mean = arr.mean(axis=0)
        half = np.zeros_like(mean)
        if n >= 2:
            sd = arr.std(axis=0, ddof=1)
            half = stats.t.ppf(0.975, n - 1) * sd / np.sqrt(n)
        color = FLEET_COLOR.get(fleet, None)
        ls = "--" if algo == "multi_chomp" else "-"
        label = f"{ALGO_SHORT[algo]} {fleet} (n={n})"
        ax.fill_between(grid, mean - half, mean + half, color=color, alpha=0.15, linewidth=0)
        ax.plot(grid, mean, ls, color=color, linewidth=2.2, label=label)
        tidy.append(
            pd.DataFrame(
                {
                    "curve": label,
                    "elapsed_sec": grid,
                    "mean": mean,
                    "ci_lo": mean - half,
                    "ci_hi": mean + half,
                    "n_runs": n,
                }
            )
        )
if tidy:
    pd.concat(tidy, ignore_index=True).to_csv(OUT_DIR / "completed_tasks_over_time_ci_grouped.csv", index=False)
    ax.axvline(DEADLINE_SEC, color="gray", linestyle=":", linewidth=1.5, label="deadline (300 s)")
    ax.set_xlabel("Elapsed time [s]")
    ax.set_ylabel("Completed tasks")
    ax.set_title("Completed tasks over time, r2/r4/r6 grouped (mean ± 95% CI)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=9)
    fig.tight_layout()
    out_png = OUT_DIR / "completed_tasks_over_time_ci_grouped.png"
    fig.savefig(out_png, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"saved {out_png}")

# --- Panel B: r6 scenarios (grouped, mixed, random) with distinct colors ---
fig, ax = plt.subplots(figsize=(10, 6))
tidy = []
scenarios = [s for s in ["grouped", "mixed", "random"] if any(r.fleet == "r6" and r.scenario == s for r in runs)]
scenario_colors = {"grouped": "#009E73", "mixed": "#D55E00", "random": "#CC79A7"}
for scenario in scenarios:
    color = scenario_colors[scenario]
    for algo in ALGO_ORDER:
        curves = []
        for r in runs:
            if r.fleet != "r6" or r.algo != algo or r.scenario != scenario:
                continue
            ec = completed_series(r)
            if ec is None:
                continue
            curves.append(completed_curve(ec[0], ec[1], grid))
        if not curves:
            continue
        arr = np.vstack(curves)
        n = arr.shape[0]
        mean = arr.mean(axis=0)
        half = np.zeros_like(mean)
        if n >= 2:
            sd = arr.std(axis=0, ddof=1)
            half = stats.t.ppf(0.975, n - 1) * sd / np.sqrt(n)
        ls = "--" if algo == "multi_chomp" else "-"
        label = f"{ALGO_SHORT[algo]} r6 {scenario} (n={n})"
        ax.fill_between(grid, mean - half, mean + half, color=color, alpha=0.15, linewidth=0)
        ax.plot(grid, mean, ls, color=color, linewidth=2.2, label=label)
        tidy.append(
            pd.DataFrame(
                {
                    "curve": label,
                    "elapsed_sec": grid,
                    "mean": mean,
                    "ci_lo": mean - half,
                    "ci_hi": mean + half,
                    "n_runs": n,
                }
            )
        )
if tidy:
    pd.concat(tidy, ignore_index=True).to_csv(OUT_DIR / "completed_tasks_over_time_ci_r6_scenarios.csv", index=False)
    ax.axvline(DEADLINE_SEC, color="gray", linestyle=":", linewidth=1.5, label="deadline (300 s)")
    ax.set_xlabel("Elapsed time [s]")
    ax.set_ylabel("Completed tasks")
    ax.set_title("Completed tasks over time, r6 scenarios (grouped/mixed/random, mean ± 95% CI)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=9)
    fig.tight_layout()
    out_png = OUT_DIR / "completed_tasks_over_time_ci_r6_scenarios.png"
    fig.savefig(out_png, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"saved {out_png}")