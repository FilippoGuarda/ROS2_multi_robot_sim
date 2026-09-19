"""Prints a consolidated table of all statistics used in the reviewer-response figures.

Outputs:
    - a formatted table to the terminal
    - output/all_results_table.csv (one row per (algo, fleet, scenario) setup)
"""
import numpy as np
import pandas as pd

from logstats_common import (
    ALGO_ORDER,
    ALGO_SHORT,
    DEADLINE_SEC,
    FLEET_ORDER,
    OUT_DIR,
    SAFETY_DISTANCE,
    ci95,
    collect_completion_per_run,
    collect_safety_per_run,
    discover_runs,
    metrics_runs,
    alloc_runs,
    resolve_time_event,
    time_event_samples,
)

runs_all = discover_runs()
metrics = metrics_runs(runs_all)
alloc = alloc_runs(runs_all)

OUT_DIR.mkdir(exist_ok=True)

# --- Safety / distance ---
safety = collect_safety_per_run(metrics)
safety_agg = []
for (algo, fleet, scenario), g in safety.groupby(["algo", "fleet", "scenario"]):
    m, half = ci95(g["run_min_distance"])
    safety_agg.append(
        {
            "algo": algo,
            "fleet": fleet,
            "scenario": scenario,
            "n_runs": int(len(g)),
            "min_distance_mean_m": m,
            "min_distance_std_m": float(g["run_min_distance"].std(ddof=1)) if len(g) > 1 else np.nan,
            "min_distance_ci95_m": half,
            "min_distance_worst_m": float(g["run_min_distance"].min()),
            "violation_rate_mean_pct": float(g["violation_rate_pct"].mean()),
            "violation_rate_std_pct": float(g["violation_rate_pct"].std(ddof=1)) if len(g) > 1 else np.nan,
            "runs_with_violations": int((g["violation_samples"] > 0).sum()),
        }
    )
safety_df = pd.DataFrame(safety_agg)

# --- Task completion ---
completion = collect_completion_per_run(alloc)
completion_agg = []
for (algo, fleet, scenario), g in completion.groupby(["algo", "fleet", "scenario"]):
    m, half = ci95(g["completed_at_deadline"])
    completion_agg.append(
        {
            "algo": algo,
            "fleet": fleet,
            "scenario": scenario,
            "n_runs": int(len(g)),
            "completed_mean": m,
            "completed_std": float(g["completed_at_deadline"].std(ddof=1)) if len(g) > 1 else np.nan,
            "completed_ci95": half,
            "completed_min": int(g["completed_at_deadline"].min()),
            "completed_max": int(g["completed_at_deadline"].max()),
            "makespan_mean_sec": float(g["makespan_sec"].mean()) if len(g) > 1 else float(g["makespan_sec"].iloc[0]),
        }
    )
completion_df = pd.DataFrame(completion_agg)

# --- Computation time ---
TIME_EVENT = "CHOMP_TIME_FULL"
TIME_UNIT_SCALE = 1.0
VALUE_COLUMN = None
event = resolve_time_event(metrics, TIME_EVENT)

comp_time_rows = []
for r in metrics:
    s = time_event_samples(r, event, VALUE_COLUMN)
    if s.empty:
        continue
    v = s["cycle_time"].to_numpy() * TIME_UNIT_SCALE
    comp_time_rows.append(
        {
            "algo": r.algo,
            "fleet": r.fleet,
            "scenario": r.scenario,
            "seed": r.seed,
            "run_ts": r.run_ts,
            "n_cycles": int(v.size),
            "cycle_time_mean": float(v.mean()),
            "cycle_time_median": float(np.median(v)),
            "cycle_time_p95": float(np.percentile(v, 95)),
            "cycle_time_max": float(v.max()),
            "total_compute_time": float(v.sum()),
        }
    )
comp_time_per_run = pd.DataFrame(comp_time_rows)

comp_time_agg = []
for (algo, fleet, scenario), g in comp_time_per_run.groupby(["algo", "fleet", "scenario"]):
    m, half = ci95(g["cycle_time_mean"])
    comp_time_agg.append(
        {
            "algo": algo,
            "fleet": fleet,
            "scenario": scenario,
            "n_runs": int(len(g)),
            "cycle_time_mean_s": m,
            "cycle_time_std_s": float(g["cycle_time_mean"].std(ddof=1)) if len(g) > 1 else np.nan,
            "cycle_time_ci95_s": half,
            "cycle_time_median_pooled_s": float(g["cycle_time_median"].median()),
            "cycle_time_p95_pooled_s": float(g["cycle_time_p95"].max()),
            "cycle_time_max_pooled_s": float(g["cycle_time_max"].max()),
            "total_compute_time_mean_s": float(g["total_compute_time"].mean()),
        }
    )
comp_time_df = pd.DataFrame(comp_time_agg)

# --- Merge all into one table ---
all_df = safety_df.merge(completion_df, on=["algo", "fleet", "scenario", "n_runs"], how="outer")
all_df = all_df.merge(comp_time_df, on=["algo", "fleet", "scenario", "n_runs"], how="outer")

# Reorder columns for readability
cols = [
    "algo", "fleet", "scenario", "n_runs",
    "min_distance_mean_m", "min_distance_std_m", "min_distance_ci95_m", "min_distance_worst_m",
    "violation_rate_mean_pct", "violation_rate_std_pct", "runs_with_violations",
    "completed_mean", "completed_std", "completed_ci95", "completed_min", "completed_max", "makespan_mean_sec",
    "cycle_time_mean_s", "cycle_time_std_s", "cycle_time_ci95_s",
    "cycle_time_median_pooled_s", "cycle_time_p95_pooled_s", "cycle_time_max_pooled_s",
    "total_compute_time_mean_s",
]
all_df = all_df[[c for c in cols if c in all_df.columns]]

# --- Print to terminal ---
pd.set_option("display.width", 220)
pd.set_option("display.max_columns", None)
print("\n=== Consolidated results table (one row per setup) ===\n")
print(all_df.to_string(index=False, na_rep="—"))

# --- Save CSV ---
out_csv = OUT_DIR / "all_results_table.csv"
all_df.to_csv(out_csv, index=False)
print(f"\nSaved CSV: {out_csv}")