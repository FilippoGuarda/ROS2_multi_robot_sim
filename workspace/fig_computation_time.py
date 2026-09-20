"""Computation-time comparison for batch and rolling CHOMP.

The graph uses three explicit columns per experimental setup:

  1. Batch multi-CHOMP: full CHOMP/replan time only.
  2. Rolling CHOMP: full replan time.
  3. Rolling CHOMP: partial-update time.

There is deliberately no batch partial-update column because batch
multi-CHOMP does not perform partial updates.

The two rolling timing events are configured below. Based on the current logs:
  CHOMP_TIME_FULL = full CHOMP optimization timing.
  REPLAN_FULL     = full rolling replan timing.

If your partial-update event has a different name, change PARTIAL_TIME_EVENT
to that exact event name after checking the `event` column in the metrics CSV.

Outputs:
    output/computation_time_per_cycle.png
    output/computation_time_per_run.csv
    output/computation_time_summary.csv
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

from logstats_common import (
    ALGO_LONG,
    ALGO_ORDER,
    OUT_DIR,
    ci95,
    discover_runs,
    metrics_runs,
    setup_order,
    time_event_samples,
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

# --------------------------------------------------------------------------- #
# Explicit event configuration
# --------------------------------------------------------------------------- #
BATCH_FULL_TIME_EVENT = "CHOMP_TIME_FULL"
ROLLING_FULL_TIME_EVENT = "REPLAN_FULL"
PARTIAL_TIME_EVENT = "CHOMP_TIME_PARTIAL"
TIME_UNIT_SCALE = 1.0  # use 1000.0 if values are seconds but should be shown in ms
VALUE_COLUMN = None

EVENT_LABELS = {
    "batch_full": "Batch multi-CHOMP\nfull",
    "rolling_full": "Rolling CHOMP\nfull replan",
    "rolling_partial": "Rolling CHOMP\npartial update",
}
EVENT_COLORS = {
    "batch_full": "#E69F00",
    "rolling_full": "#0072B2",
    "rolling_partial": "#56B4E9",
}


def validate_event(runs, event):
    """Fail with available event names if an explicit event is absent."""
    available = set()
    for r in runs:
        df = pd.read_csv(r.path, usecols=["event"])
        available.update(str(x) for x in df["event"].dropna().unique())
    if event not in available:
        raise SystemExit(
            f"Configured timing event '{event}' was not found. Available events:\n  "
            + "\n  ".join(sorted(available))
            + "\nSet the corresponding *_TIME_EVENT variable in fig_computation_time.py."
        )


def samples_for(r, event):
    s = time_event_samples(r, event, VALUE_COLUMN)
    if s.empty:
        return np.array([], dtype=float)
    return s["cycle_time"].to_numpy(dtype=float) * TIME_UNIT_SCALE


runs = discover_runs()
metrics = metrics_runs(runs)
if not metrics:
    raise SystemExit("No metrics runs were found.")

# Validate all three names before processing, so a typo is reported clearly.
for event in (BATCH_FULL_TIME_EVENT, ROLLING_FULL_TIME_EVENT, PARTIAL_TIME_EVENT):
    validate_event(metrics, event)

OUT_DIR.mkdir(exist_ok=True)

# Collect a separate per-run statistic for every method/event combination.
rows = []
for r in metrics:
    if r.algo == "multi_chomp":
        event_map = {"batch_full": BATCH_FULL_TIME_EVENT}
    elif r.algo == "rolling_chomp":
        event_map = {
            "rolling_full": ROLLING_FULL_TIME_EVENT,
            "rolling_partial": PARTIAL_TIME_EVENT,
        }
    else:
        continue

    for column, event in event_map.items():
        values = samples_for(r, event)
        if values.size == 0:
            continue
        rows.append(
            {
                "algo": r.algo,
                "fleet": r.fleet,
                "scenario": r.scenario,
                "seed": r.seed,
                "run_ts": r.run_ts,
                "measurement": column,
                "event": event,
                "n_cycles": int(values.size),
                "cycle_time_mean": float(values.mean()),
                "cycle_time_std": float(values.std(ddof=1)) if values.size > 1 else np.nan,
                "cycle_time_median": float(np.median(values)),
                "cycle_time_p95": float(np.percentile(values, 95)),
                "cycle_time_max": float(values.max()),
                "total_compute_time": float(values.sum()),
            }
        )

per_run = pd.DataFrame(rows)
if per_run.empty:
    raise SystemExit("No timing samples were found for the configured events.")
per_run.to_csv(OUT_DIR / "computation_time_per_run.csv", index=False)

# Aggregate the same values used in the graph.
summary_rows = []
for (fleet, scenario, measurement), g in per_run.groupby(["fleet", "scenario", "measurement"]):
    mean, half = ci95(g["cycle_time_mean"])
    summary_rows.append(
        {
            "fleet": fleet,
            "scenario": scenario,
            "measurement": measurement,
            "event": g["event"].iloc[0],
            "n_runs": int(len(g)),
            "n_cycles_total": int(g["n_cycles"].sum()),
            "cycle_time_mean_of_run_means": mean,
            "cycle_time_std_across_runs": float(g["cycle_time_mean"].std(ddof=1)) if len(g) > 1 else np.nan,
            "cycle_time_ci95": half,
            "cycle_time_median_across_runs": float(g["cycle_time_median"].median()),
            "cycle_time_p95_across_runs": float(g["cycle_time_p95"].median()),
            "cycle_time_max_across_runs": float(g["cycle_time_max"].max()),
            "total_compute_time_mean": float(g["total_compute_time"].mean()),
        }
    )
summary = pd.DataFrame(summary_rows)
summary.to_csv(OUT_DIR / "computation_time_summary.csv", index=False)

# Create columns for each setup. The same graph contains all three timing
# categories; missing categories are left empty rather than fabricated.
setups = setup_order(metrics)
columns = ["batch_full", "rolling_full", "rolling_partial"]
x = np.arange(len(setups) * 3, dtype=float)
fig, ax = plt.subplots(figsize=(max(12.0, 2.1 * len(setups)), 6.5))
bar_width = 0.78
x_labels = []
for i, (fleet, scenario) in enumerate(setups):
    x_labels.extend([f"{fleet} {scenario}\nbatch", f"{fleet} {scenario}\nroll. full", f"{fleet} {scenario}\nroll. partial"])
    for j, measurement in enumerate(columns):
        g = per_run[(per_run["fleet"] == fleet) & (per_run["scenario"] == scenario) & (per_run["measurement"] == measurement)]
        if g.empty:
            continue
        mean, half = ci95(g["cycle_time_mean"])
        err = 0.0 if np.isnan(half) else half
        xpos = i * 3 + j
        ax.bar(
            xpos,
            mean,
            width=bar_width,
            color=EVENT_COLORS[measurement],
            alpha=0.88,
            yerr=err,
            capsize=3,
            error_kw={"ecolor": "black", "lw": 1.1},
        )
        sd = g["cycle_time_mean"].std(ddof=1)
        annotation = f"{mean:.4g}"
        if pd.notna(sd):
            annotation += f"\n±{sd:.2g}"
        annotation += f"\n(n={len(g)})"
        ax.annotate(
            annotation,
            (xpos, mean + err),
            xytext=(0, 4),
            textcoords="offset points",
            ha="center",
            va="bottom",
            fontsize=7.5,
        )

# Add visual separators between setups.
for i in range(1, len(setups)):
    ax.axvline(i * 3 - 0.5, color="gray", linewidth=0.7, alpha=0.5)

unit = "s" if TIME_UNIT_SCALE == 1.0 else "ms"
ax.set_xticks(x)
ax.set_xticklabels(x_labels, rotation=35, ha="right")
ax.set_ylabel(f"Mean timing per update/cycle [{unit}]")
ax.set_title(
    "Computation time: batch full solve vs rolling full replan vs rolling partial update\n"
    "(bars: mean across runs; error bars: 95% CI; annotations: mean ± standard deviation, n)"
)
ax.grid(True, axis="y", alpha=0.3)
handles = [
    Patch(facecolor=EVENT_COLORS[m], alpha=0.88, label=EVENT_LABELS[m])
    for m in columns
]
ax.legend(handles=handles, loc="best")
fig.tight_layout()
out_png = OUT_DIR / "computation_time_per_cycle.png"
fig.savefig(out_png, dpi=600, bbox_inches="tight")
plt.close(fig)
print(f"saved {out_png}")
print(f"batch full event: {BATCH_FULL_TIME_EVENT}")
print(f"rolling full event: {ROLLING_FULL_TIME_EVENT}")
print(f"rolling partial event: {PARTIAL_TIME_EVENT}")