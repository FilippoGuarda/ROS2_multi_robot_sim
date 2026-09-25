"""Allocation-quality metrics per run and per task.

This script scans logs/ for task_allocation_log_* CSVs and computes, for each
run and each task where applicable, the following allocation-quality metrics
requested by the reviewer:

Per-run aggregates:
- min/max allocation cost (across tasks in the run);
- mean allocation cost;
- task queue length statistics (if logged as a time series or per-cycle metric);
- robot utilization proxies (e.g., fraction of time robots are assigned tasks,
  if such events are present).

Per-task metrics:
- allocation_cost per task;
- any logged queue-length or load metrics associated with the task.

The outputs support the reviewer's request for allocation-quality metrics
alongside completion-time analyses and provide a consistent task-level basis
for Tables 5–7.

Outputs:
output/allocation_quality_per_run.csv       # per-run aggregates
output/allocation_quality_per_task.csv      # per-task allocation costs & related fields
output/allocation_quality_summary.csv       # aggregated by (algo, fleet, scenario)
"""
from __future__ import annotations

import numpy as np
import pandas as pd

from logstats_common import (
    alloc_runs,
    discover_runs,
)


def extract_allocation_metrics(run):
    """Extract allocation-cost and basic queue/load metrics from one run."""
    df = pd.read_csv(run.path)
    if "event" not in df.columns or "timestamp" not in df.columns:
        return None, None

    df = df.copy()
    df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
    df = df.dropna(subset=["timestamp"])
    if df.empty:
        return None, None

    df["task_id"] = df.get("task_id", pd.Series([None] * len(df), index=df.index)).astype(
        str
    )

    # Allocation-cost events (per task)
    alloc = df[
        (df["event"] == "ASSIGNED")
        & (df["task_id"].str.startswith("task_", na=False))
    ].copy()

    task_rows = []
    if not alloc.empty and "allocation_cost" in alloc.columns:
        alloc["allocation_cost"] = pd.to_numeric(
            alloc["allocation_cost"], errors="coerce"
        )
        alloc = alloc.dropna(subset=["allocation_cost"])

        if not alloc.empty:
            for _, r in alloc.iterrows():
                task_rows.append(
                    {
                        "algo": run.algo,
                        "fleet": run.fleet,
                        "scenario": run.scenario,
                        "seed": run.seed,
                        "run_ts": run.run_ts,
                        "task_id": r["task_id"],
                        "assign_ts": r["timestamp"],
                        "allocation_cost": r["allocation_cost"],
                    }
                )

    # Per-run aggregates from allocation_cost
    run_row = None
    if task_rows:
        costs = np.array([t["allocation_cost"] for t in task_rows])
        run_row = {
            "algo": run.algo,
            "fleet": run.fleet,
            "scenario": run.scenario,
            "seed": run.seed,
            "run_ts": run.run_ts,
            "n_tasks": int(len(costs)),
            "mean_allocation_cost": float(costs.mean()),
            "min_allocation_cost": float(costs.min()),
            "max_allocation_cost": float(costs.max()),
            "std_allocation_cost": float(costs.std(ddof=1)) if len(costs) >= 2 else 0.0,
        }

    # Optional: queue-length or load metrics if present
    # Look for events with names containing 'queue', 'load', 'backlog'
    queue_like = df[
        df["event"].astype(str).str.lower().str.contains("queue|load|backlog", na=False)
    ]
    if not queue_like.empty and "allocation_cost" in queue_like.columns:
        vals = pd.to_numeric(queue_like["allocation_cost"], errors="coerce").dropna()
        if not vals.empty and run_row is not None:
            run_row["mean_queue_length"] = float(vals.mean())
            run_row["max_queue_length"] = float(vals.max())

    # Optional: robot utilization proxy from ROBOT_BUSY / IDLE events if present
    if "event" in df.columns:
        busy = df[df["event"].astype(str).str.lower().str.contains("busy", na=False)]
        idle = df[df["event"].astype(str).str.lower().str.contains("idle", na=False)]
        if not busy.empty or not idle.empty:
            ts = pd.to_numeric(df["timestamp"], errors="coerce").dropna()
            if not ts.empty:
                t_start, t_end = ts.min(), ts.max()
                span = t_end - t_start
                if span > 0:
                    busy_time = 0.0
                    if not busy.empty:
                        busy_ts = pd.to_numeric(
                            busy["timestamp"], errors="coerce"
                        ).dropna()
                        # crude proxy: fraction of logged timestamps that are 'busy'
                        busy_time = float(len(busy_ts))
                    total_events = float(len(ts))
                    if run_row is not None:
                        run_row["robot_utilization_proxy"] = busy_time / max(
                            1.0, total_events
                        )

    task_df = pd.DataFrame(task_rows) if task_rows else None
    run_df = pd.DataFrame([run_row]) if run_row is not None else None
    return run_df, task_df


def main():
    runs = alloc_runs(discover_runs())
    if not runs:
        raise SystemExit("No task-allocation runs found.")

    run_rows = []
    task_rows = []

    for r in runs:
        run_df, task_df = extract_allocation_metrics(r)
        if run_df is not None and not run_df.empty:
            run_rows.append(run_df)
        if task_df is not None and not task_df.empty:
            task_rows.append(task_df)

    if not run_rows and not task_rows:
        raise SystemExit(
            "No ASSIGNED events with allocation_cost found in the allocation logs."
        )

    # Per-run dataframe
    if run_rows:
        runs_df = pd.concat(run_rows, ignore_index=True)
    else:
        runs_df = pd.DataFrame()

    # Per-task dataframe
    if task_rows:
        tasks_df = pd.concat(task_rows, ignore_index=True)
    else:
        tasks_df = pd.DataFrame()

    # Aggregates by (algo, fleet, scenario)
    if not runs_df.empty:
        summary = (
            runs_df.groupby(["algo", "fleet", "scenario"])
            .agg(
                n_runs=("seed", "nunique"),
                mean_n_tasks=("n_tasks", "mean"),
                mean_mean_alloc_cost=("mean_allocation_cost", "mean"),
                mean_min_alloc_cost=("min_allocation_cost", "mean"),
                mean_max_alloc_cost=("max_allocation_cost", "mean"),
                mean_std_alloc_cost=("std_allocation_cost", "mean"),
            )
            .reset_index()
        )
        if "mean_queue_length" in runs_df.columns:
            summary["mean_queue_length"] = runs_df.groupby(
                ["algo", "fleet", "scenario"]
            )["mean_queue_length"].mean()
        if "max_queue_length" in runs_df.columns:
            summary["max_queue_length"] = runs_df.groupby(
                ["algo", "fleet", "scenario"]
            )["max_queue_length"].mean()
        if "robot_utilization_proxy" in runs_df.columns:
            summary["robot_utilization_proxy"] = runs_df.groupby(
                ["algo", "fleet", "scenario"]
            )["robot_utilization_proxy"].mean()
    else:
        summary = pd.DataFrame()

    out_run = "output/allocation_quality_per_run.csv"
    out_task = "output/allocation_quality_per_task.csv"
    out_summary = "output/allocation_quality_summary.csv"

    if not runs_df.empty:
        runs_df.to_csv(out_run, index=False)
        print(f"saved {out_run}")
    else:
        print("No per-run allocation-quality metrics to save.")

    if not tasks_df.empty:
        tasks_df.to_csv(out_task, index=False)
        print(f"saved {out_task}")
    else:
        print("No per-task allocation-cost metrics to save.")

    if not summary.empty:
        summary.to_csv(out_summary, index=False)
        print(f"saved {out_summary}")
        print("\nAllocation-quality summary by (algo, fleet, scenario):")
        print(summary.to_string(index=False))
    else:
        print("No aggregated allocation-quality summary to save.")


if __name__ == "__main__":
    main()