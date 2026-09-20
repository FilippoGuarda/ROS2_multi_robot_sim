"""Task-level collision rate based on measured robot distance.

A completed task is counted as a collision if, at any recorded time during
that task, the measured minimum inter-robot distance is strictly below
SAFETY_DISTANCE. The logged collision_flag is not used.

Outputs:
output/collision_rate_distance_threshold.png
output/collision_per_run_distance_threshold.csv
output/collision_summary_distance_threshold.csv
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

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
    ALGO_COLOR,
    ALGO_LONG,
    ALGO_ORDER,
    ALGO_SHORT,
    OUT_DIR,
    alloc_runs,
    ci95,
    discover_runs,
    setup_order,
)

SAFETY_DISTANCE = 0.4


def _numeric_series(frame, names):
    for name in names:
        if name in frame.columns:
            values = pd.to_numeric(frame[name], errors="coerce").dropna()
            if not values.empty:
                return values.to_numpy(dtype=float)
    return np.array([], dtype=float)


def distance_values_from_object(obj):
    """Extract recorded distance values from common run/task structures."""
    if obj is None:
        return np.array([], dtype=float)

    if isinstance(obj, pd.DataFrame):
        return _numeric_series(
            obj,
            (
                "min_distance",
                "minimum_distance",
                "inter_robot_distance",
                "distance",
                "distance_m",
            ),
        )

    if isinstance(obj, dict):
        for key in (
            "min_distance",
            "minimum_distance",
            "inter_robot_distance",
            "distance",
            "distance_m",
        ):
            if key in obj:
                values = pd.to_numeric(pd.Series(obj[key]), errors="coerce").dropna()
                if not values.empty:
                    return values.to_numpy(dtype=float)
        for value in obj.values():
            values = distance_values_from_object(value)
            if values.size:
                return values
        return np.array([], dtype=float)

    if isinstance(obj, (list, tuple)):
        parts = [distance_values_from_object(value) for value in obj]
        parts = [part for part in parts if part.size]
        return np.concatenate(parts) if parts else np.array([], dtype=float)

    return np.array([], dtype=float)


def distance_values_from_task(task):
    """Find distance measurements attached to one completed task."""
    if isinstance(task, pd.Series):
        frame = task.to_frame().T
    elif isinstance(task, dict):
        frame = pd.DataFrame([task])
    else:
        frame = None

    if frame is not None:
        direct = _numeric_series(
            frame,
            (
                "min_distance",
                "minimum_distance",
                "inter_robot_distance",
                "distance",
                "distance_m",
            ),
        )
        if direct.size:
            return direct

        for key in (
            "distance_log",
            "distance_history",
            "distance_trace",
            "metrics",
            "trajectory",
        ):
            if key in task:
                values = distance_values_from_object(task[key])
                if values.size:
                    return values

    return distance_values_from_object(task)


def task_is_distance_collision(task):
    values = distance_values_from_task(task)
    return bool(values.size and np.any(values < SAFETY_DISTANCE))


def completed_tasks_from_run(run):
    """Return completed task records from a run using available alloc data."""
    if isinstance(run, pd.DataFrame):
        frame = run.copy()
    elif isinstance(run, dict):
        for key in (
            "completed_tasks",
            "tasks",
            "allocations",
            "task_log",
            "records",
        ):
            if key in run:
                value = run[key]
                if isinstance(value, pd.DataFrame):
                    frame = value.copy()
                    break
                if isinstance(value, list):
                    frame = pd.DataFrame(value)
                    break
        else:
            frame = pd.DataFrame([run])
    else:
        frame = None

    if frame is None or frame.empty:
        return []

    completed_columns = [
        column for column in ("completed", "status", "task_status")
        if column in frame.columns
    ]
    if completed_columns:
        column = completed_columns[0]
        if column == "completed":
            values = frame[column].astype(str).str.lower()
            frame = frame[values.isin(("true", "1", "completed", "done", "success"))]
        else:
            values = frame[column].astype(str).str.lower()
            frame = frame[values.isin(("completed", "done", "success", "succeeded"))]

    return [row for _, row in frame.iterrows()]


def collision_count_for_run(run):
    tasks = completed_tasks_from_run(run)
    if not tasks:
        return 0, 0
    flags = [task_is_distance_collision(task) for task in tasks]
    return int(sum(flags)), int(len(flags))


runs_all = discover_runs()
alloc = alloc_runs(runs_all)

records = []
for run in alloc:
    collision_tasks, completed_total = collision_count_for_run(run)
    if isinstance(run, dict):
        algo = run.get("algo")
        fleet = run.get("fleet")
        scenario = run.get("scenario")
        seed = run.get("seed")
        run_ts = run.get("run_ts")
    else:
        algo = getattr(run, "algo", None)
        fleet = getattr(run, "fleet", None)
        scenario = getattr(run, "scenario", None)
        seed = getattr(run, "seed", None)
        run_ts = getattr(run, "run_ts", None)

    records.append({
        "algo": algo,
        "fleet": fleet,
        "scenario": scenario,
        "seed": seed,
        "run_ts": run_ts,
        "completed_total": completed_total,
        "collision_tasks": collision_tasks,
        "collision_rate_pct": (
            100.0 * collision_tasks / completed_total
            if completed_total else np.nan
        ),
    })

per_run = pd.DataFrame(records)
OUT_DIR.mkdir(exist_ok=True)
per_run.to_csv(OUT_DIR / "collision_per_run_distance_threshold.csv", index=False)

rows = []
for (algo, fleet, scenario), group in per_run.groupby(
    ["algo", "fleet", "scenario"], dropna=False
):
    mean, half = ci95(group["collision_rate_pct"].dropna())
    rows.append({
        "algo": algo,
        "fleet": fleet,
        "scenario": scenario,
        "n_runs": int(len(group)),
        "completed_total": int(group["completed_total"].sum()),
        "collision_tasks_total": int(group["collision_tasks"].sum()),
        "collision_rate_mean_pct": mean,
        "collision_rate_std_pct": (
            group["collision_rate_pct"].std(ddof=1)
            if len(group) > 1 else np.nan
        ),
        "collision_rate_ci95_pct": half,
        "runs_with_collisions": int((group["collision_tasks"] > 0).sum()),
    })

summary = pd.DataFrame(rows)
summary.to_csv(OUT_DIR / "collision_summary_distance_threshold.csv", index=False)

setups = setup_order(alloc)
fig, ax = plt.subplots(figsize=(max(7.0, 1.45 * len(setups)), 5.5))
bar_width = 0.34

for i, (fleet, scenario) in enumerate(setups):
    for j, algo in enumerate(ALGO_ORDER):
        group = per_run[
            (per_run["algo"] == algo)
            & (per_run["fleet"] == fleet)
            & (per_run["scenario"] == scenario)
        ]
        if group.empty:
            continue

        mean, half = ci95(group["collision_rate_pct"].dropna())
        error = 0.0 if np.isnan(half) else half
        position = i + (j - 0.5) * bar_width
        ax.bar(
            position,
            mean,
            width=bar_width * 0.9,
            color=ALGO_COLOR[algo],
            alpha=0.88,
            yerr=error,
            capsize=3,
            error_kw={"ecolor": "black", "lw": 1.1},
        )

ax.set_xticks(range(len(setups)))
ax.set_xticklabels([f"{fleet} {scenario}" for fleet, scenario in setups])
ax.set_ylabel("Collision rate [%]")
ax.set_ylim(bottom=0.0)
ax.grid(True, axis="y", alpha=0.25)
ax.spines[["top", "right"]].set_visible(False)
ax.legend(
    handles=[
        Patch(facecolor=ALGO_COLOR[algo], label=ALGO_LONG[algo])
        for algo in ALGO_ORDER
    ],
    loc="best",
    frameon=False,
)
fig.tight_layout()
fig.savefig(OUT_DIR / "collision_rate_distance_threshold.png", dpi=600, bbox_inches="tight")
plt.close(fig)
print(f"saved {OUT_DIR / 'collision_rate_distance_threshold.png'}")
