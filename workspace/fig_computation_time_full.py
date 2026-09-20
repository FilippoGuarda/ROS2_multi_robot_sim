"""Average computation time for full and partial replanning.

Outputs two separate figures:

1. output/computation_time_multi_chomp_full.png
   Batch multi-CHOMP full replanning time, separated by scenario.

2. output/computation_time_rolling_chomp_full_partial.png
   Rolling CHOMP full-replanning and partial-replanning times, separated by
   scenario.

Each bar is the mean of the per-run means. Error bars are 95% t-confidence
intervals across runs. Individual run means are overlaid as points.

The current log schema uses:
    CHOMP_TIME_FULL    -> full CHOMP solve/replanning
    CHOMP_TIME_PARTIAL -> partial CHOMP update

Set TIME_UNIT_SCALE to 1000.0 if the stored duration values are seconds but
milliseconds are desired on the axes and in the CSV output.
"""
from __future__ import annotations

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import stats

from logstats_common import (
    ALGO_LONG,
    FLEET_ORDER,
    OUT_DIR,
    SCENARIO_ORDER,
    discover_runs,
    metrics_runs,
    time_event_samples,
)

FULL_EVENT = "CHOMP_TIME_FULL"
PARTIAL_EVENT = "CHOMP_TIME_PARTIAL"
TIME_UNIT_SCALE = 1.0
VALUE_COLUMN = "duration"  # use None for generic numeric-column auto-detection

SCENARIO_COLORS = {
    "grouped": "#009E73",
    "mixed": "#D55E00",
    "random": "#CC79A7",
    "dynamic": "#56B4E9",
}

plt.rcParams.update({
    "font.size": 18,
    "axes.titlesize": 18,
    "axes.labelsize": 18,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.fontsize": 18,
    "figure.titlesize": 18,
})


def available_events(metrics):
    events = set()
    for r in metrics:
        df = pd.read_csv(r.path, usecols=["event"])
        events.update(str(v) for v in df["event"].dropna().unique())
    return sorted(events)


def confidence_interval(values):
    values = np.asarray(values, dtype=float)
    mean = float(values.mean())
    if values.size < 2:
        return mean, 0.0
    half = float(stats.t.ppf(0.975, values.size - 1) * values.std(ddof=1) / np.sqrt(values.size))
    return mean, half


def collect_samples(metrics, algo, event, measurement):
    rows = []
    for r in metrics:
        if r.algo != algo:
            continue
        samples = time_event_samples(r, event, VALUE_COLUMN)
        if samples.empty:
            continue
        values = samples["cycle_time"].to_numpy(dtype=float) * TIME_UNIT_SCALE
        rows.append(
            {
                "algo": r.algo,
                "fleet": r.fleet,
                "scenario": r.scenario,
                "seed": r.seed,
                "run_ts": r.run_ts,
                "measurement": measurement,
                "event": event,
                "n_cycles": int(values.size),
                "mean_cycle_time": float(values.mean()),
                "std_cycle_time_within_run": float(values.std(ddof=1)) if values.size > 1 else np.nan,
                "median_cycle_time": float(np.median(values)),
                "p95_cycle_time": float(np.percentile(values, 95)),
                "max_cycle_time": float(values.max()),
                "total_compute_time": float(values.sum()),
            }
        )
    return rows


def plot_measurements(data, measurements, title, output_name):
    scenarios = [s for s in SCENARIO_ORDER if s in set(data["scenario"])]
    scenarios += sorted(set(data["scenario"]) - set(SCENARIO_ORDER))
    fleets = [f for f in FLEET_ORDER if f in set(data["fleet"])]
    setups = [(f, s) for f in fleets for s in scenarios if ((data["fleet"] == f) & (data["scenario"] == s)).any()]

    fig, ax = plt.subplots(figsize=(max(10, 2.0 * len(setups)), 6.5))
    x = np.arange(len(setups), dtype=float)
    width = 0.34

    for j, measurement in enumerate(measurements):
        sub = data[data["measurement"] == measurement]
        means = []
        errors = []
        positions = []
        for i, (fleet, scenario) in enumerate(setups):
            vals = sub[(sub["fleet"] == fleet) & (sub["scenario"] == scenario)]["mean_cycle_time"].to_numpy()
            if vals.size == 0:
                continue
            mean, half = confidence_interval(vals)
            means.append(mean)
            errors.append(half)
            positions.append(x[i] + (j - (len(measurements) - 1) / 2) * width)
            rng = np.random.default_rng(1000 + i + 100 * j)
            ax.scatter(
                positions[-1] + rng.uniform(-0.045, 0.045, vals.size),
                vals,
                s=28,
                color=SCENARIO_COLORS.get(scenario, "#444444"),
                edgecolor="black",
                linewidth=0.45,
                zorder=3,
            )
        # Plot each scenario with its own color while preserving the measurement hatch.
        for pos, mean, err, (fleet, scenario) in zip(positions, means, errors, setups):
            vals = sub[(sub["fleet"] == fleet) & (sub["scenario"] == scenario)]["mean_cycle_time"].to_numpy()
            if vals.size == 0:
                continue
            ax.bar(
                pos,
                mean,
                width=width * 0.88,
                yerr=err,
                capsize=3,
                color=SCENARIO_COLORS.get(scenario, "#444444"),
                alpha=0.82 if measurement == "partial_replanning" else 0.82,
                edgecolor="black",
                linewidth=0.6,
                hatch="//" if measurement == "partial_replanning" else "",
                error_kw={"ecolor": "black", "lw": 1.1},
            )
            sd = vals.std(ddof=1) if vals.size > 1 else np.nan
            # text = f"{mean:.4g}\n±{sd:.2g}\nn={len(vals)}" if pd.notna(sd) else f"{mean:.4g}\nn={len(vals)}"
            # ax.annotate(text, (pos, mean + err), xytext=(0, 4), textcoords="offset points", ha="center", va="bottom", fontsize=7)

    ax.set_xticks(x)
    ax.set_xticklabels([f"{f} {s}" for f, s in setups], rotation=35, ha="right")
    unit = "s" if TIME_UNIT_SCALE == 1.0 else "ms"
    ax.set_ylabel(f"Mean computation time per replanning [{unit}]")
    ax.set_title(title)
    ax.grid(True, axis="y", alpha=0.3)

    scenario_handles = [
        plt.Rectangle((0, 0), 1, 1, color=SCENARIO_COLORS.get(s, "#444444"), alpha=0.82, label=s)
        for s in scenarios
    ]
    measurement_handles = [
        plt.Rectangle((0, 0), 1, 1, facecolor="none", edgecolor="black", hatch="//" if m == "partial_replanning" else "", label=m.replace("_", " "))
        for m in measurements
    ]
    ax.legend(handles=scenario_handles + measurement_handles, loc="best", ncol=2, fontsize=12)
    fig.tight_layout()
    out_path = OUT_DIR / output_name
    fig.savefig(out_path, dpi=600, bbox_inches="tight")
    plt.close(fig)
    print(f"saved {out_path}")


def main():
    runs = discover_runs()
    metrics = metrics_runs(runs)
    if not metrics:
        raise SystemExit("No metrics runs found.")
    available = set(available_events(metrics))
    required = {FULL_EVENT, PARTIAL_EVENT}
    missing = required - available
    if missing:
        raise SystemExit(
            "Required timing event(s) missing: " + ", ".join(sorted(missing))
            + "\nAvailable events: " + ", ".join(sorted(available))
        )
    OUT_DIR.mkdir(exist_ok=True)

    rows = []
    rows.extend(collect_samples(metrics, "multi_chomp", FULL_EVENT, "full_replanning"))
    rows.extend(collect_samples(metrics, "rolling_chomp", FULL_EVENT, "full_replanning"))
    rows.extend(collect_samples(metrics, "rolling_chomp", PARTIAL_EVENT, "partial_replanning"))
    per_run = pd.DataFrame(rows)
    if per_run.empty:
        raise SystemExit("No timing samples found for the configured events.")
    per_run.to_csv(OUT_DIR / "computation_time_full_partial_per_run.csv", index=False)

    summary_rows = []
    for (algo, fleet, scenario, measurement), g in per_run.groupby(["algo", "fleet", "scenario", "measurement"]):
        mean, half = confidence_interval(g["mean_cycle_time"])
        summary_rows.append(
            {
                "algo": algo,
                "fleet": fleet,
                "scenario": scenario,
                "measurement": measurement,
                "event": g["event"].iloc[0],
                "n_runs": int(len(g)),
                "n_cycles_total": int(g["n_cycles"].sum()),
                "mean_of_run_means": mean,
                "std_of_run_means": float(g["mean_cycle_time"].std(ddof=1)) if len(g) > 1 else np.nan,
                "ci95_half_width": half,
                "median_of_run_medians": float(g["median_cycle_time"].median()),
                "p95_across_run_p95": float(g["p95_cycle_time"].median()),
                "max_cycle_time": float(g["max_cycle_time"].max()),
                "mean_total_compute_time": float(g["total_compute_time"].mean()),
            }
        )
    pd.DataFrame(summary_rows).to_csv(OUT_DIR / "computation_time_full_partial_summary.csv", index=False)

    multi = per_run[per_run["algo"] == "multi_chomp"]
    rolling = per_run[per_run["algo"] == "rolling_chomp"]
    plot_measurements(
        multi,
        ["full_replanning"],
        "Batch multi-CHOMP full replanning time by scenario",
        "computation_time_multi_chomp_full.png",
    )
    plot_measurements(
        rolling,
        ["full_replanning", "partial_replanning"],
        "Rolling CHOMP full and partial replanning time by scenario",
        "computation_time_rolling_chomp_full_partial.png",
    )


if __name__ == "__main__":
    main()
