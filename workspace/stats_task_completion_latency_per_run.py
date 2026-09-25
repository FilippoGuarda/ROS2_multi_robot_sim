"""Per-task completion latency statistics from task_allocation_log_*.

For each task in each run, this script computes the time between assignment
and completion (task-level latency). It then aggregates these latencies to
run-level statistics suitable for significance testing (Tables 5–7).

Expected event names in the allocation logs:
- "ASSIGNED": task assignment event (with task_id, robot_id, timestamp)
- "COMPLETED": task completion event (with task_id, timestamp)

The latency for a task is:
    latency = timestamp_COMPLETED - timestamp_ASSIGNED

Run-level statistics include:
- mean, median, std, min, max latency across tasks in the run;
- number of tasks with both assignment and completion events;
- number of tasks completed by the deadline.

Outputs:
output/task_completion_latency_per_run.csv
"""
from __future__ import annotations

import numpy as np
import pandas as pd

from logstats_common import (
    DEADLINE_SEC,
    alloc_runs,
    discover_runs,
)


def task_latencies_for_run(run):
    """Extract per-task latencies (completion - assignment) for one run."""
    df = pd.read_csv(run.path)
    if "event" not in df.columns or "timestamp" not in df.columns or "task_id" not in df.columns:
        return None, None

    df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
    df = df.dropna(subset=["timestamp"])
    if df.empty:
        return None, None

    t0 = df["timestamp"].min()

    # Assignment events
    assigned = df[
        (df["event"] == "ASSIGNED")
        & (df["task_id"].astype(str).str.startswith("task_"))
    ].copy()
    if assigned.empty:
        return None, None

    assigned["timestamp"] = pd.to_numeric(assigned["timestamp"], errors="coerce")
    assigned = assigned.dropna(subset=["timestamp"])

    # Completion events
    completed = df[
        (df["event"] == "COMPLETED")
        & (df["task_id"].astype(str).str.startswith("task_"))
    ].copy()
    if completed.empty:
        return None, None

    completed["timestamp"] = pd.to_numeric(completed["timestamp"], errors="coerce")
    completed = completed.dropna(subset=["timestamp"])

    # Match tasks by task_id: take first assignment and first completion per task.
    assigned_first = (
        assigned.groupby("task_id", sort=False)["timestamp"]
        .first()
        .reset_index()
        .rename(columns={"timestamp": "assigned_ts"})
    )
    completed_first = (
        completed.groupby("task_id", sort=False)["timestamp"]
        .first()
        .reset_index()
        .rename(columns={"timestamp": "completed_ts"})
    )

    merged = assigned_first.merge(completed_first, on="task_id", how="inner")
    if merged.empty:
        return None, None

    merged["latency_sec"] = merged["completed_ts"] - merged["assigned_ts"]
    merged = merged[merged["latency_sec"] >= 0]
    if merged.empty:
        return None, None

    merged["elapsed_at_completion"] = merged["completed_ts"] - t0

    return merged, t0


def run_latency_stats(run):
    """Aggregate per-task latencies to run-level statistics."""
    tasks, t0 = task_latencies_for_run(run)
    if tasks is None or tasks.empty:
        return None

    latencies = tasks["latency_sec"].to_numpy(dtype=float)
    elapsed_at_completion = tasks["elapsed_at_completion"].to_numpy(dtype=float)

    n_tasks = int(len(latencies))
    n_by_deadline = int((elapsed_at_completion <= DEADLINE_SEC).sum())

    mean_lat = float(latencies.mean())
    median_lat = float(np.median(latencies))
    std_lat = float(latencies.std(ddof=1)) if latencies.size >= 2 else 0.0
    min_lat = float(latencies.min())
    max_lat = float(latencies.max())

    return {
        "algo": run.algo,
        "fleet": run.fleet,
        "scenario": run.scenario,
        "seed": run.seed,
        "run_ts": run.run_ts,
        "n_tasks_with_latency": n_tasks,
        "n_tasks_completed_by_deadline": n_by_deadline,
        "mean_task_latency_sec": mean_lat,
        "median_task_latency_sec": median_lat,
        "std_task_latency_sec": std_lat,
        "min_task_latency_sec": min_lat,
        "max_task_latency_sec": max_lat,
    }


def main():
    runs = alloc_runs(discover_runs())
    if not runs:
        raise SystemExit("No task-allocation runs found.")

    rows = []
    for r in runs:
        stats = run_latency_stats(r)
        if stats is None:
            continue
        rows.append(stats)

    if not rows:
        raise SystemExit(
            "No matching ASSIGNED/COMPLETED task events found in the allocation logs."
        )

    df = pd.DataFrame(rows)

    print("Run-level task-completion latency statistics:")
    print(
        df.groupby(["algo", "fleet", "scenario"]).agg(
            n_runs=("seed", "size"),
            mean_n_tasks=("n_tasks_with_latency", "mean"),
            mean_mean_latency=("mean_task_latency_sec", "mean"),
            mean_median_latency=("median_task_latency_sec", "mean"),
        ).to_string()
    )

    out_csv = "output/task_completion_latency_per_run.csv"
    pd.DataFrame(rows).to_csv(out_csv, index=False)
    print(f"saved {out_csv}")


if __name__ == "__main__":
    main()