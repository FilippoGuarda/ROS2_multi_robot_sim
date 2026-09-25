"""Compute task-completion-time statistics from all task-allocation CSV logs.

For every allocation log in:
    logs/<algorithm>/<fleet>/<scenario>/task_allocation_log_*.csv

the script extracts COMPLETED task events, computes each task completion time
relative to the start of that run, then aggregates statistics at two levels:

1. Per run:
   - number of completed tasks;
   - mean/variance/std of task completion times within that run;
   - median, min, max, and final completion time (makespan).

2. Per algorithm/fleet/scenario setup:
   - mean and variance of per-run mean completion time;
   - mean and variance of per-run makespan;
   - pooled mean/variance across all completed task events;
   - 95% t-confidence interval for the per-run mean completion time.

Outputs:
    output/task_completion_times_per_task.csv
    output/task_completion_times_per_run.csv
    output/task_completion_time_statistics.csv

The final CSV has one row per algorithm/fleet/scenario setup. It covers all
setups found automatically, including r2/r4/r6 grouped and r6 grouped/mixed/
random/dynamic configurations.
"""
from __future__ import annotations

import numpy as np
import pandas as pd
from scipy import stats

from logstats_common import (
    ALGO_ORDER,
    ALGO_SHORT,
    FLEET_ORDER,
    OUT_DIR,
    SCENARIO_ORDER,
    alloc_runs,
    discover_runs,
)


def ci95(values: np.ndarray) -> tuple[float, float]:
    """Return mean and two-sided 95% t-CI half-width."""
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if values.size == 0:
        return np.nan, np.nan
    mean = float(values.mean())
    if values.size < 2:
        return mean, np.nan
    standard_error = values.std(ddof=1) / np.sqrt(values.size)
    half_width = float(stats.t.ppf(0.975, values.size - 1) * standard_error)
    return mean, half_width


def ordered_setups(df: pd.DataFrame) -> list[tuple[str, str, str]]:
    algos = [a for a in ALGO_ORDER if a in set(df["algo"])]
    algos += sorted(set(df["algo"]) - set(algos))
    fleets = [f for f in FLEET_ORDER if f in set(df["fleet"])]
    fleets += sorted(set(df["fleet"]) - set(fleets))
    scenarios = [s for s in SCENARIO_ORDER if s in set(df["scenario"])]
    scenarios += sorted(set(df["scenario"]) - set(scenarios))
    return [
        (algo, fleet, scenario)
        for fleet in fleets
        for scenario in scenarios
        for algo in algos
        if ((df["algo"] == algo) & (df["fleet"] == fleet) & (df["scenario"] == scenario)).any()
    ]


def main():
    runs = alloc_runs(discover_runs())
    if not runs:
        raise SystemExit("No task-allocation logs were found under logs/.")

    OUT_DIR.mkdir(exist_ok=True)
    task_rows = []
    run_rows = []

    for run in runs:
        df = pd.read_csv(run.path)
        required = {"timestamp", "event", "task_id"}
        missing = required - set(df.columns)
        if missing:
            print(f"Skipping {run.path}: missing columns {sorted(missing)}")
            continue

        df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
        df = df.dropna(subset=["timestamp"])
        if df.empty:
            continue

        run_start = float(df["timestamp"].min())
        completed = df[
            (df["event"].astype(str) == "COMPLETED")
            & (df["task_id"].astype(str).str.startswith("task_"))
        ].copy()
        completed = completed.sort_values("timestamp")

        # A task must be counted only once. If a logger writes duplicate
        # COMPLETED events, retain the first completion timestamp.
        completed = completed.drop_duplicates(subset=["task_id"], keep="first")
        completed["completion_time_sec"] = completed["timestamp"] - run_start
        completed = completed[completed["completion_time_sec"] >= 0.0]

        values = completed["completion_time_sec"].to_numpy(dtype=float)
        for _, row in completed.iterrows():
            task_rows.append({
                "algo": run.algo,
                "algorithm_label": ALGO_SHORT.get(run.algo, run.algo),
                "fleet": run.fleet,
                "scenario": run.scenario,
                "seed": run.seed,
                "run_ts": run.run_ts,
                "task_id": row["task_id"],
                "robot_id": row.get("robot_id", ""),
                "completion_timestamp": float(row["timestamp"]),
                "completion_time_sec": float(row["completion_time_sec"]),
            })

        run_rows.append({
            "algo": run.algo,
            "algorithm_label": ALGO_SHORT.get(run.algo, run.algo),
            "fleet": run.fleet,
            "scenario": run.scenario,
            "seed": run.seed,
            "run_ts": run.run_ts,
            "n_completed_tasks": int(values.size),
            "mean_completion_time_sec": float(values.mean()) if values.size else np.nan,
            "variance_completion_time_sec2": float(values.var(ddof=1)) if values.size > 1 else np.nan,
            "std_completion_time_sec": float(values.std(ddof=1)) if values.size > 1 else np.nan,
            "median_completion_time_sec": float(np.median(values)) if values.size else np.nan,
            "min_completion_time_sec": float(values.min()) if values.size else np.nan,
            "max_completion_time_sec": float(values.max()) if values.size else np.nan,
            "makespan_sec": float(values.max()) if values.size else np.nan,
        })

    if not task_rows:
        raise SystemExit("No COMPLETED events with task_* IDs were found in allocation logs.")

    task_df = pd.DataFrame(task_rows)
    run_df = pd.DataFrame(run_rows)
    task_df.to_csv(OUT_DIR / "task_completion_times_per_task.csv", index=False)
    run_df.to_csv(OUT_DIR / "task_completion_times_per_run.csv", index=False)

    summary_rows = []
    for algo, fleet, scenario in ordered_setups(run_df):
        run_group = run_df[
            (run_df["algo"] == algo)
            & (run_df["fleet"] == fleet)
            & (run_df["scenario"] == scenario)
        ]
        task_group = task_df[
            (task_df["algo"] == algo)
            & (task_df["fleet"] == fleet)
            & (task_df["scenario"] == scenario)
        ]

        run_means = run_group["mean_completion_time_sec"].dropna().to_numpy(dtype=float)
        run_makespans = run_group["makespan_sec"].dropna().to_numpy(dtype=float)
        pooled_times = task_group["completion_time_sec"].dropna().to_numpy(dtype=float)
        mean_of_run_means, ci_half = ci95(run_means)

        summary_rows.append({
            "algo": algo,
            "algorithm_label": ALGO_SHORT.get(algo, algo),
            "fleet": fleet,
            "scenario": scenario,
            "n_runs": int(len(run_group)),
            "total_completed_tasks": int(len(task_group)),
            "completed_tasks_per_run_mean": float(run_group["n_completed_tasks"].mean()),
            "completed_tasks_per_run_variance": float(run_group["n_completed_tasks"].var(ddof=1)) if len(run_group) > 1 else np.nan,
            "completion_time_mean_of_run_means_sec": mean_of_run_means,
            "completion_time_variance_across_runs_sec2": float(run_means.var(ddof=1)) if run_means.size > 1 else np.nan,
            "completion_time_std_across_runs_sec": float(run_means.std(ddof=1)) if run_means.size > 1 else np.nan,
            "completion_time_ci95_half_width_sec": ci_half,
            "completion_time_ci95_lower_sec": mean_of_run_means - ci_half if np.isfinite(ci_half) else np.nan,
            "completion_time_ci95_upper_sec": mean_of_run_means + ci_half if np.isfinite(ci_half) else np.nan,
            "completion_time_pooled_mean_sec": float(pooled_times.mean()) if pooled_times.size else np.nan,
            "completion_time_pooled_variance_sec2": float(pooled_times.var(ddof=1)) if pooled_times.size > 1 else np.nan,
            "completion_time_pooled_std_sec": float(pooled_times.std(ddof=1)) if pooled_times.size > 1 else np.nan,
            "completion_time_pooled_median_sec": float(np.median(pooled_times)) if pooled_times.size else np.nan,
            "completion_time_pooled_q25_sec": float(np.quantile(pooled_times, 0.25)) if pooled_times.size else np.nan,
            "completion_time_pooled_q75_sec": float(np.quantile(pooled_times, 0.75)) if pooled_times.size else np.nan,
            "completion_time_pooled_min_sec": float(pooled_times.min()) if pooled_times.size else np.nan,
            "completion_time_pooled_max_sec": float(pooled_times.max()) if pooled_times.size else np.nan,
            "makespan_mean_sec": float(run_makespans.mean()) if run_makespans.size else np.nan,
            "makespan_variance_across_runs_sec2": float(run_makespans.var(ddof=1)) if run_makespans.size > 1 else np.nan,
            "makespan_std_across_runs_sec": float(run_makespans.std(ddof=1)) if run_makespans.size > 1 else np.nan,
        })

    summary_df = pd.DataFrame(summary_rows)
    output_csv = OUT_DIR / "task_completion_time_statistics.csv"
    summary_df.to_csv(output_csv, index=False)

    columns_to_print = [
        "algorithm_label",
        "fleet",
        "scenario",
        "n_runs",
        "total_completed_tasks",
        "completion_time_mean_of_run_means_sec",
        "completion_time_variance_across_runs_sec2",
        "completion_time_std_across_runs_sec",
        "completion_time_ci95_lower_sec",
        "completion_time_ci95_upper_sec",
        "makespan_mean_sec",
        "makespan_variance_across_runs_sec2",
    ]
    print("\n=== Task-completion-time statistics by experimental setup ===\n")
    print(summary_df[columns_to_print].to_string(index=False, na_rep="N/A"))
    print(f"\nSaved per-task completion events: {OUT_DIR / 'task_completion_times_per_task.csv'}")
    print(f"Saved per-run completion statistics: {OUT_DIR / 'task_completion_times_per_run.csv'}")
    print(f"Saved aggregate statistics: {output_csv}")


if __name__ == "__main__":
    main()
