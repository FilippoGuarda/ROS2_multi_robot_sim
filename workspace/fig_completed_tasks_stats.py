"""Task-completion statistics with std and 95% CI across runs.

Addresses reviewer comments on Table 4: report variability across runs
(standard deviation or confidence intervals) instead of averages only.

Outputs (one graph per file):
    output/completed_tasks_stats.png
    output/completed_tasks_per_run.csv
    output/completed_tasks_summary_stats.csv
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
    DEADLINE_SEC,
    OUT_DIR,
    alloc_runs,
    ci95,
    collect_completion_per_run,
    discover_runs,
    setup_order,
)

runs_all = discover_runs()
alloc = alloc_runs(runs_all)
per_run = collect_completion_per_run(alloc)
OUT_DIR.mkdir(exist_ok=True)
per_run.to_csv(OUT_DIR / "completed_tasks_per_run.csv", index=False)

rows = []
for (algo, fleet, scenario), g in per_run.groupby(["algo", "fleet", "scenario"]):
    m, half = ci95(g["completed_at_deadline"])
    mk, hk = ci95(g["makespan_sec"])
    rows.append(
        {
            "algo": algo,
            "fleet": fleet,
            "scenario": scenario,
            "n_runs": int(len(g)),
            "completed_mean": m,
            "completed_std": g["completed_at_deadline"].std(ddof=1) if len(g) > 1 else float("nan"),
            "completed_ci95": half,
            "completed_ci_lo": m - (half if not np.isnan(half) else 0.0),
            "completed_ci_hi": m + (half if not np.isnan(half) else 0.0),
            "completed_min": int(g["completed_at_deadline"].min()),
            "completed_max": int(g["completed_at_deadline"].max()),
            "makespan_mean_sec": mk,
            "makespan_ci95_sec": hk,
        }
    )
summary = pd.DataFrame(rows)
summary.to_csv(OUT_DIR / "completed_tasks_summary_stats.csv", index=False)

# Two panels: (A) r2/r4/r6 grouped, (B) r6 scenarios (grouped/mixed/random) side-by-side
setups = setup_order(alloc)
fig, axes = plt.subplots(1, 2, figsize=(14, 6))

# Panel A: r2/r4/r6 grouped
ax = axes[0]
grouped_setups = [(f, "grouped") for f in ["r2", "r4", "r6"] if any(r.fleet == f and r.scenario == "grouped" for r in alloc)]
bar_w = 0.34
labels_a = []
for i, (fleet, scenario) in enumerate(grouped_setups):
    counts = []
    for j, algo in enumerate(ALGO_ORDER):
        g = per_run[
            (per_run["algo"] == algo)
            & (per_run["fleet"] == fleet)
            & (per_run["scenario"] == scenario)
        ]
        if g.empty:
            counts.append((ALGO_SHORT[algo], 0))
            continue
        m, half = ci95(g["completed_at_deadline"])
        err = 0.0 if np.isnan(half) else half
        sd = g["completed_at_deadline"].std(ddof=1)
        pos = i + (j - 0.5) * bar_w
        ax.bar(
            pos,
            m,
            width=bar_w * 0.92,
            color=ALGO_COLOR[algo],
            alpha=0.85,
            yerr=err,
            capsize=3,
            error_kw=dict(ecolor="black", lw=1.2),
        )
        # txt = f"{m:.1f} \u00b1 {sd:.1f}" if pd.notna(sd) else f"{m:.1f}"
        # ax.annotate(txt, (pos, m + err), textcoords="offset points", xytext=(0, 4), ha="center", va="bottom", fontsize=8)
    #     counts.append((ALGO_SHORT[algo], int(len(g))))
    labels_a.append(f"{fleet}")

ax.set_xticks(range(len(grouped_setups)))
ax.set_xticklabels(labels_a)
ax.set_ylabel(f"Completed tasks at {DEADLINE_SEC:.0f}s deadline")
ax.set_title("fleet size: r2/r4/r6")
ax.grid(True, axis="y", alpha=0.3)
handles = [Patch(facecolor=ALGO_COLOR[a], alpha=0.85, label=ALGO_LONG[a]) for a in ALGO_ORDER]
ax.legend(handles=handles, loc="best")

# Panel B: r6 scenarios (grouped, mixed, random)
ax = axes[1]
r6_scenarios = [s for s in ["grouped", "mixed", "random"] if any(r.fleet == "r6" and r.scenario == s for r in alloc)]
bar_w = 0.34
labels_b = []
for i, scenario in enumerate(r6_scenarios):
    counts = []
    for j, algo in enumerate(ALGO_ORDER):
        g = per_run[
            (per_run["algo"] == algo)
            & (per_run["fleet"] == "r6")
            & (per_run["scenario"] == scenario)
        ]
        if g.empty:
            counts.append((ALGO_SHORT[algo], 0))
            continue
        m, half = ci95(g["completed_at_deadline"])
        err = 0.0 if np.isnan(half) else half
        sd = g["completed_at_deadline"].std(ddof=1)
        pos = i + (j - 0.5) * bar_w
        ax.bar(
            pos,
            m,
            width=bar_w * 0.92,
            color=ALGO_COLOR[algo],
            alpha=0.85,
            yerr=err,
            capsize=3,
            error_kw=dict(ecolor="black", lw=1.2),
        )
        # txt = f"{m:.1f} \u00b1 {sd:.1f}" if pd.notna(sd) else f"{m:.1f}"
        # ax.annotate(txt, (pos, m + err), textcoords="offset points", xytext=(0, 4), ha="center", va="bottom", fontsize=8)
        # counts.append((ALGO_SHORT[algo], int(len(g))))
    labels_b.append(f"{scenario}")

ax.set_xticks(range(len(r6_scenarios)))
ax.set_xticklabels(labels_b)
# ax.set_ylabel(f"Completed tasks at {DEADLINE_SEC:.0f} s deadline")
ax.set_title("r6 scenarios")
ax.grid(True, axis="y", alpha=0.3)
ax.legend(handles=handles, loc="best")

fig.tight_layout()
out_png = OUT_DIR / "completed_tasks_stats.png"
fig.savefig(out_png, dpi=600, bbox_inches="tight")
plt.close(fig)
print(f"saved {out_png}")