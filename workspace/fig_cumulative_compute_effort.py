"""Cumulative CHOMP computation effort over the mission.

Addresses reviewer comments on the fairness of the batch multi-CHOMP vs
rolling-CHOMP comparison: total computational effort spent by each method over
the run, which reflects the different cold-start / warm-start iteration
budgets (batch: high up-front cost; rolling: amortised cost across updates).

Configuration (top of file):
    TIME_EVENT       exact event name in the metrics logs; None = auto-detect
    TIME_UNIT_SCALE  1.0 if the logged values are seconds, 1000.0 if milliseconds
    VALUE_COLUMN     column holding the timing value; None = auto-detect

Outputs one PNG per scenario (one graph per file):
    output/cumulative_compute_effort_<scenario>.png
    output/compute_effort_per_run.csv
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import stats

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
    ALGO_ORDER,
    ALGO_SHORT,
    DEADLINE_SEC,
    FLEET_COLOR,
    FLEET_ORDER,
    OUT_DIR,
    SCENARIO_ORDER,
    discover_runs,
    metrics_runs,
    resolve_time_event,
    time_event_samples,
)

TIME_EVENT = "CHOMP_TIME_FULL"
TIME_UNIT_SCALE = 1.0
VALUE_COLUMN = None

runs_all = discover_runs()
metrics = metrics_runs(runs_all)
event = resolve_time_event(metrics, TIME_EVENT)
unit = "s" if TIME_UNIT_SCALE == 1.0 else "ms"
OUT_DIR.mkdir(exist_ok=True)

grid = np.arange(0.0, DEADLINE_SEC + 0.5, 1.0)
curves: dict[tuple[str, str, str], list[np.ndarray]] = {}
rows = []
for r in metrics:
    s = time_event_samples(r, event, VALUE_COLUMN)
    if s.empty:
        continue
    s = s.sort_values("elapsed_sec")
    cum = np.cumsum(s["cycle_time"].to_numpy() * TIME_UNIT_SCALE)
    curve = np.interp(grid, s["elapsed_sec"].to_numpy(), cum, left=0.0)
    curves.setdefault((r.scenario, r.algo, r.fleet), []).append(curve)
    rows.append(
        {
            "algo": r.algo,
            "fleet": r.fleet,
            "scenario": r.scenario,
            "seed": r.seed,
            "run_ts": r.run_ts,
            "n_cycles": int(len(s)),
            "total_compute_time": float(cum[-1]),
            "compute_fraction_pct": float(100.0 * cum[-1] / DEADLINE_SEC),
        }
    )
per_run = pd.DataFrame(rows)
if per_run.empty:
    raise SystemExit(f"No samples found for event '{event}'.")
per_run.to_csv(OUT_DIR / "compute_effort_per_run.csv", index=False)

scenarios = [s for s in SCENARIO_ORDER if any(k[0] == s for k in curves)]
scenarios += sorted({k[0] for k in curves} - set(SCENARIO_ORDER))
for scenario in scenarios:
    fig, ax = plt.subplots(figsize=(10, 6))
    fleets = [f for f in FLEET_ORDER if (scenario, f) in {(k[0], k[2]) for k in curves}]
    for fleet in fleets:
        for algo in ALGO_ORDER:
            cs = curves.get((scenario, algo, fleet))
            if not cs:
                continue
            arr = np.vstack(cs)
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
    ax.axvline(DEADLINE_SEC, color="gray", linestyle=":", linewidth=1.5, label="deadline (300 s)")
    ax.set_xlabel("Elapsed time [s]")
    ax.set_ylabel(f"Cumulative computation time [{unit}]")
    ax.set_title(
        f"Cumulative CHOMP computation effort, {scenario} scenario\n"
        f"(log event: {event}; mean across runs, band: 95% CI)"
    )
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=9)
    fig.tight_layout()
    out_png = OUT_DIR / f"cumulative_compute_effort_{scenario}.png"
    fig.savefig(out_png, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"saved {out_png}")