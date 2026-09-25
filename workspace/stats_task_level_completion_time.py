"""Task-level assignment-to-completion time statistics with significance tests.

This script scans logs/ for task_allocation_log_* CSVs and, for each
individual task event, computes:

- task_id
- assignment timestamp
- completion timestamp
- elapsed time between assignment and completion (seconds)

It then aggregates these task-level durations by (algo, fleet, scenario) and
reports:

- descriptive statistics (mean, median, variance, std, min, max, quantiles);
- nonparametric two-sample tests (Mann–Whitney U) comparing rolling_chomp
  vs multi_chomp within each (fleet, scenario);
- effect sizes (rank-biserial correlation);
- bootstrap confidence intervals for the difference in medians.

The output is suitable for the reviewer's completion-time significance tests
(Tables 5–7) and addresses:

- statistical significance (p-values, CIs, effect sizes);
- distributional information (quantiles, min/max);
- consistent protocol across tables (task-level analysis with clear n).

Outputs:
output/task_level_completion_time_raw.csv       # one row per completed task
output/task_level_completion_time_summary.csv   # descriptive stats by algo/fleet/scenario
output/task_level_completion_time_tests.csv     # significance tests & effect sizes
"""
from __future__ import annotations

import numpy as np
import pandas as pd
from scipy import stats

from logstats_common import (
    alloc_runs,
    discover_runs,
)


def extract_task_durations(run):
    """Extract assignment-to-completion durations for all tasks in one run."""
    df = pd.read_csv(run.path)
    if "event" not in df.columns or "timestamp" not in df.columns:
        return None

    df = df.copy()
    df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
    df = df.dropna(subset=["timestamp"])
    if df.empty or "task_id" not in df.columns:
        return None

    df["task_id"] = df["task_id"].astype(str)

    assign = df[
        (df["event"] == "ASSIGNED")
        & (df["task_id"].str.startswith("task_", na=False))
    ].copy()
    if assign.empty:
        return None

    complete = df[
        (df["event"] == "COMPLETED")
        & (df["task_id"].str.startswith("task_", na=False))
    ].copy()
    if complete.empty:
        return None

    assign_min = (
        assign.groupby("task_id")["timestamp"]
        .min()
        .reset_index()
        .rename(columns={"timestamp": "assign_ts"})
    )
    complete_min = (
        complete.groupby("task_id")["timestamp"]
        .min()
        .reset_index()
        .rename(columns={"timestamp": "complete_ts"})
    )

    merged = assign_min.merge(complete_min, on="task_id", how="inner")
    if merged.empty:
        return None

    merged["duration_sec"] = merged["complete_ts"] - merged["assign_ts"]
    merged = merged[merged["duration_sec"] >= 0]

    if merged.empty:
        return None

    merged["algo"] = run.algo
    merged["fleet"] = run.fleet
    merged["scenario"] = run.scenario
    merged["seed"] = run.seed
    merged["run_ts"] = run.run_ts

    return merged[
        [
            "algo",
            "fleet",
            "scenario",
            "seed",
            "run_ts",
            "task_id",
            "assign_ts",
            "complete_ts",
            "duration_sec",
        ]
    ]


def bootstrap_ci_diff_median(x, y, n_boot=2000, alpha=0.05):
    """Bootstrap CI for difference in medians (y - x)."""
    rng = np.random.default_rng(0)
    nx, ny = len(x), len(y)
    med_diff = np.median(y) - np.median(x)

    boots = []
    for _ in range(n_boot):
        xb = rng.choice(x, size=nx, replace=True)
        yb = rng.choice(y, size=ny, replace=True)
        boots.append(np.median(yb) - np.median(xb))

    boots = np.asarray(boots)
    lo, hi = np.percentile(boots, [100 * alpha / 2, 100 * (1 - alpha / 2)])
    return float(lo), float(hi), float(med_diff)


def rank_biserial(x, y):
    """Rank-biserial correlation as an effect size for Mann–Whitney U."""
    combined = np.concatenate([x, y])
    ranks = stats.rankdata(combined, method="average")
    n1, n2 = len(x), len(y)
    R_y = ranks[n1:].sum()
    U = R_y - n2 * (n2 + 1) / 2
    if n1 * n2 == 0:
        return np.nan
    r = 2 * U / (n1 * n2) - 1
    return float(r)


def main():
    runs = alloc_runs(discover_runs())
    if not runs:
        raise SystemExit("No task-allocation runs found.")

    all_rows = []
    for r in runs:
        df = extract_task_durations(r)
        if df is None or df.empty:
            continue
        all_rows.append(df)

    if not all_rows:
        raise SystemExit(
            "No matching ASSIGNED/COMPLETED task events found in the allocation logs."
        )

    raw = pd.concat(all_rows, ignore_index=True)
    out_raw = "output/task_level_completion_time_raw.csv"
    raw.to_csv(out_raw, index=False)

    # Descriptive statistics by (algo, fleet, scenario)
    def quantiles(s):
        q = s.quantile([0.0, 0.025, 0.25, 0.5, 0.75, 0.975, 1.0])
        return pd.Series(
            {
                "min": float(q.iloc[0]),
                "q025": float(q.iloc[1]),
                "q25": float(q.iloc[2]),
                "median": float(q.iloc[3]),
                "q75": float(q.iloc[4]),
                "q975": float(q.iloc[5]),
                "max": float(q.iloc[6]),
            }
        )

    desc_agg = (
        raw.groupby(["algo", "fleet", "scenario"])["duration_sec"]
        .agg(
            n_tasks="size",
            mean="mean",
            median="median",
            std="std",
            var="var",
        )
        .reset_index()
    )

    quantile_agg = (
        raw.groupby(["algo", "fleet", "scenario"])["duration_sec"]
        .apply(quantiles)
        .reset_index()
    )

    desc = desc_agg.merge(quantile_agg, on=["algo", "fleet", "scenario"], how="inner")

    out_summary = "output/task_level_completion_time_summary.csv"
    desc.to_csv(out_summary, index=False)

    # Significance tests: rolling_chomp vs multi_chomp within each (fleet, scenario)
    test_rows = []

    setups = (
        raw.groupby(["fleet", "scenario"])["algo"]
        .apply(lambda g: tuple(sorted(g.unique())))
        .reset_index()
    )

    for _, row in setups.iterrows():
        fleet = row["fleet"]
        scenario = row["scenario"]
        algos_present = set(row["algo"])
        if not {"multi_chomp", "rolling_chomp"}.issubset(algos_present):
            continue

        sub = raw[(raw["fleet"] == fleet) & (raw["scenario"] == scenario)]
        x = sub[sub["algo"] == "multi_chomp"]["duration_sec"].to_numpy()
        y = sub[sub["algo"] == "rolling_chomp"]["duration_sec"].to_numpy()

        if len(x) == 0 or len(y) == 0:
            continue

        u_stat, p_val = stats.mannwhitneyu(x, y, alternative="two-sided")
        r_rb = rank_biserial(x, y)
        lo, hi, med_diff = bootstrap_ci_diff_median(x, y, n_boot=2000)

        test_rows.append(
            {
                "fleet": fleet,
                "scenario": scenario,
                "n_multi": int(len(x)),
                "n_rolling": int(len(y)),
                "median_multi": float(np.median(x)),
                "median_rolling": float(np.median(y)),
                "median_diff": float(med_diff),
                "ci_lower_median_diff": float(lo),
                "ci_upper_median_diff": float(hi),
                "mann_whitney_u": float(u_stat),
                "p_value_two_sided": float(p_val),
                "rank_biserial_r": float(r_rb),
            }
        )

    tests = pd.DataFrame(test_rows)
    out_tests = "output/task_level_completion_time_tests.csv"
    if not tests.empty:
        tests.to_csv(out_tests, index=False)
    else:
        pd.DataFrame(
            columns=[
                "fleet",
                "scenario",
                "n_multi",
                "n_rolling",
                "median_multi",
                "median_rolling",
                "median_diff",
                "ci_lower_median_diff",
                "ci_upper_median_diff",
                "mann_whitney_u",
                "p_value_two_sided",
                "rank_biserial_r",
            ]
        ).to_csv(out_tests, index=False)

    print("Task-level assignment-to-completion time summary (descriptive):")
    print(desc.to_string(index=False))
    print("\nSignificance tests (rolling_chomp vs multi_chomp):")
    if not tests.empty:
        print(tests.to_string(index=False))
    else:
        print("(no paired comparisons found)")
    print(f"\nsaved {out_raw}")
    print(f"saved {out_summary}")
    print(f"saved {out_tests}")


if __name__ == "__main__":
    main()