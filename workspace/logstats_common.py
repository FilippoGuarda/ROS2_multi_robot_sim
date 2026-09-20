"""Shared run-discovery and statistics utilities for the reviewer-response figures.

Expected log layout (relative to the directory the scripts are run from):

    logs/<algorithm>/<fleet>/<scenario>/*.csv

with <algorithm> in {multi_chomp, rolling_chomp}, <fleet> in {r2, r4, r6},
<scenario> in {dynamic, grouped, mixed, random}, and file names of the form

    multi_chomp_metrics_original_t15_s15_original_coordinator_20260916_085832.csv
    task_allocation_log_ours_t15_s42_multi_chomp_scip_ours_20260918_135848.csv
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import stats

# --------------------------------------------------------------------------- #
# Configuration
# --------------------------------------------------------------------------- #
LOGS_DIR = Path("logs")
OUT_DIR = Path("output")

SAFETY_DISTANCE = 0.4   # m, inter-robot safety threshold
DEADLINE_SEC = 300.0    # s, mission deadline

ALGO_ORDER = ["multi_chomp", "rolling_chomp"]
ALGO_LONG = {
    "multi_chomp": "Batch multi-CHOMP (baseline)",
    "rolling_chomp": "Rolling CHOMP (ours)",
}
ALGO_SHORT = {"multi_chomp": "multi_chomp", "rolling_chomp": "rolling_chomp"}
ALGO_COLOR = {"multi_chomp": "#E69F00", "rolling_chomp": "#0072B2"}

FLEET_ORDER = ["r2", "r4", "r6"]
FLEET_COLOR = {"r2": "#009E73", "r4": "#D55E00", "r6": "#CC79A7"}
SCENARIO_ORDER = [ "grouped", "mixed", "random", "dynamic"]

METRICS_KINDS = ("multi_chomp_metrics", "rolling_chomp_metrics")
ALLOC_KIND = "task_allocation_log"

# Event-name fragments used to auto-detect the per-cycle computation-time event.
TIME_EVENT_PATTERNS = (
    "solve", "cycle", "plan", "optim", "chomp", "comput", "duration", "iteration", "time",
)

_FILENAME_RE = re.compile(
    r"^(?P<kind>multi_chomp_metrics|rolling_chomp_metrics|task_allocation_log)"
    r"_[a-z]+_t\d+_s(?P<seed>\d+)_.+_(?P<run_ts>\d{8}_\d{6})\.csv$"
)


@dataclass(frozen=True)
class Run:
    algo: str
    fleet: str
    scenario: str
    seed: int
    run_ts: str
    kind: str
    path: Path

    @property
    def setup(self) -> str:
        return f"{self.fleet} {self.scenario}"


def discover_runs(logs_dir: Path = LOGS_DIR) -> list[Run]:
    """Return every run CSV under logs_dir with metadata parsed from path + file name."""
    if not logs_dir.is_dir():
        raise SystemExit(f"Logs directory not found: {logs_dir.resolve()}")
    runs: list[Run] = []
    for algo_dir in sorted(logs_dir.iterdir()):
        if not algo_dir.is_dir():
            continue
        for fleet_dir in sorted(algo_dir.iterdir()):
            if not fleet_dir.is_dir():
                continue
            for scen_dir in sorted(fleet_dir.iterdir()):
                if not scen_dir.is_dir():
                    continue
                for f in sorted(scen_dir.glob("*.csv")):
                    m = _FILENAME_RE.match(f.name)
                    if m is None:
                        continue
                    runs.append(
                        Run(
                            algo=algo_dir.name,
                            fleet=fleet_dir.name,
                            scenario=scen_dir.name,
                            seed=int(m.group("seed")),
                            run_ts=m.group("run_ts"),
                            kind=m.group("kind"),
                            path=f,
                        )
                    )
    if not runs:
        raise SystemExit(f"No run CSVs found under {logs_dir.resolve()}")
    return runs


def metrics_runs(runs: list[Run]) -> list[Run]:
    return [r for r in runs if r.kind in METRICS_KINDS]


def alloc_runs(runs: list[Run]) -> list[Run]:
    return [r for r in runs if r.kind == ALLOC_KIND]


def setup_order(runs: list[Run]) -> list[tuple[str, str]]:
    """Ordered (fleet, scenario) pairs present in runs."""
    scenarios = [s for s in SCENARIO_ORDER if any(r.scenario == s for r in runs)]
    scenarios += sorted({r.scenario for r in runs} - set(SCENARIO_ORDER))
    fleets = [f for f in FLEET_ORDER if any(r.fleet == f for r in runs)]
    fleets += sorted({r.fleet for r in runs} - set(FLEET_ORDER))
    return [
        (f, s)
        for f in fleets
        for s in scenarios
        if any(r.fleet == f and r.scenario == s for r in runs)
    ]


# --------------------------------------------------------------------------- #
# Safety / inter-robot distance statistics
# --------------------------------------------------------------------------- #
def fleet_min_distance(run: Run) -> pd.DataFrame | None:
    """Fleet-level minimum inter-robot distance time series for one run."""
    df = pd.read_csv(run.path)
    if "event" not in df.columns or "timestamp" not in df.columns:
        return None
    df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
    sub = df[(df["event"] == "MIN_DISTANCE") & (df["robot_id"].astype(str) != "fleet")]
    sub = sub.dropna(subset=["timestamp"])
    if sub.empty or "allocation_cost" not in sub.columns:
        return None
    sub = sub.copy()
    sub["allocation_cost"] = pd.to_numeric(sub["allocation_cost"], errors="coerce")
    sub = sub.dropna(subset=["allocation_cost"])
    if sub.empty:
        return None
    t0 = sub["timestamp"].min()
    grouped = sub.groupby("timestamp")["allocation_cost"].min().sort_index()
    return pd.DataFrame(
        {"elapsed_sec": grouped.index.to_numpy() - t0, "min_distance": grouped.to_numpy()}
    )


def safety_stats(min_dist: pd.DataFrame) -> dict:
    d = min_dist["min_distance"].to_numpy()
    below = d < SAFETY_DISTANCE
    return {
        "run_min_distance": float(d.min()),
        "run_median_distance": float(np.median(d)),
        "run_mean_distance": float(d.mean()),
        "violation_rate_pct": float(100.0 * below.mean()),
        "violation_samples": int(below.sum()),
        "n_distance_samples": int(d.size),
    }


def collect_safety_per_run(runs: list[Run]) -> pd.DataFrame:
    """One row per run with distance/safety statistics."""
    rows = []
    for r in runs:
        s = fleet_min_distance(r)
        if s is None or s.empty:
            continue
        row = safety_stats(s)
        row.update(algo=r.algo, fleet=r.fleet, scenario=r.scenario, seed=r.seed, run_ts=r.run_ts)
        rows.append(row)
    if not rows:
        raise SystemExit("No MIN_DISTANCE events found in the metrics logs.")
    return pd.DataFrame(rows)


# --------------------------------------------------------------------------- #
# Task-completion statistics
# --------------------------------------------------------------------------- #
def completed_series(run: Run) -> tuple[np.ndarray, np.ndarray] | None:
    """(elapsed_sec, cumulative completed task count) for one run."""
    df = pd.read_csv(run.path)
    if "event" not in df.columns or "timestamp" not in df.columns:
        return None
    df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
    df = df.dropna(subset=["timestamp"])
    if df.empty or "task_id" not in df.columns:
        return None
    t0 = df["timestamp"].min()
    comp = df[
        (df["event"] == "COMPLETED")
        & (df["task_id"].astype(str).str.startswith("task_"))
    ].sort_values("timestamp")
    elapsed = comp["timestamp"].to_numpy() - t0
    counts = np.arange(1, len(comp) + 1)
    return elapsed, counts


def completed_curve(elapsed: np.ndarray, counts: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """Cumulative completed tasks evaluated on a common time grid."""
    if elapsed is None or len(elapsed) == 0:
        return np.zeros_like(grid, dtype=float)
    return np.interp(grid, elapsed, counts, left=0.0)


def collect_completion_per_run(runs: list[Run]) -> pd.DataFrame:
    """One row per run with task-completion statistics (no collision fields)."""
    rows = []
    for r in runs:
        ec = completed_series(r)
        if ec is None:
            continue
        elapsed, counts = ec
        at_deadline = int(completed_curve(elapsed, counts, np.array([DEADLINE_SEC]))[0])
        rows.append(
            {
                "algo": r.algo,
                "fleet": r.fleet,
                "scenario": r.scenario,
                "seed": r.seed,
                "run_ts": r.run_ts,
                "completed_at_deadline": at_deadline,
                "completed_total": int(len(counts)),
                "makespan_sec": float(elapsed[-1]) if len(elapsed) else np.nan,
            }
        )
    if not rows:
        raise SystemExit("No COMPLETED task events found in the allocation logs.")
    return pd.DataFrame(rows)


def collect_completion_with_collisions_per_run(runs: list[Run]) -> pd.DataFrame:
    """One row per run with task-completion and collision statistics.

    Requires a `collision_flag` column (0/1 or boolean) in the allocation CSVs.
    """
    rows = []
    for r in runs:
        df = pd.read_csv(r.path)
        if "event" not in df.columns or "timestamp" not in df.columns or "task_id" not in df.columns:
            continue
        df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
        df = df.dropna(subset=["timestamp"])
        if df.empty:
            continue
        t0 = df["timestamp"].min()
        comp = df[
            (df["event"] == "COMPLETED")
            & (df["task_id"].astype(str).str.startswith("task_"))
        ].copy()
        if comp.empty:
            continue
        elapsed = comp["timestamp"].to_numpy() - t0
        counts = np.arange(1, len(comp) + 1)
        at_deadline = int(completed_curve(elapsed, counts, np.array([DEADLINE_SEC]))[0])

        if "collision_flag" in comp.columns:
            coll = pd.to_numeric(comp["collision_flag"], errors="coerce").fillna(0).astype(int)
            collision_tasks = int(coll.sum())
            collision_rate_pct = 100.0 * collision_tasks / max(1, len(comp))
        else:
            collision_tasks = 0
            collision_rate_pct = 0.0

        rows.append(
            {
                "algo": r.algo,
                "fleet": r.fleet,
                "scenario": r.scenario,
                "seed": r.seed,
                "run_ts": r.run_ts,
                "completed_at_deadline": at_deadline,
                "completed_total": int(len(comp)),
                "makespan_sec": float(elapsed[-1]) if len(elapsed) else np.nan,
                "collision_tasks": collision_tasks,
                "collision_rate_pct": collision_rate_pct,
            }
        )
    if not rows:
        raise SystemExit("No COMPLETED task events found in the allocation logs.")
    return pd.DataFrame(rows)


# --------------------------------------------------------------------------- #
# Generic statistics
# --------------------------------------------------------------------------- #
def ci95(values) -> tuple[float, float]:
    """(mean, half-width of the two-sided 95% t confidence interval)."""
    a = np.asarray([v for v in values if pd.notna(v)], dtype=float)
    if a.size == 0:
        return np.nan, np.nan
    mean = float(a.mean())
    if a.size < 2:
        return mean, np.nan
    sd = float(a.std(ddof=1))
    if sd == 0.0:
        return mean, 0.0
    half = float(stats.t.ppf(0.975, a.size - 1) * sd / np.sqrt(a.size))
    return mean, half


# --------------------------------------------------------------------------- #
# Computation-time event resolution
# --------------------------------------------------------------------------- #
def resolve_time_event(runs: list[Run], time_event: str | None = None, max_files: int = 6) -> str:
    """Resolve the metrics-log event that carries per-cycle computation time.

    If `time_event` is given it is validated against the logs; otherwise the
    single event whose name matches TIME_EVENT_PATTERNS is auto-detected.
    """
    metrics = [r for r in runs if r.kind in METRICS_KINDS][:max_files]
    if not metrics:
        raise SystemExit("No metrics runs found.")
    events: set[str] = set()
    for r in metrics:
        df = pd.read_csv(r.path, usecols=["event"])
        events.update(str(e) for e in df["event"].dropna().unique())
    if time_event is not None:
        if time_event not in events:
            raise SystemExit(
                f"Configured TIME_EVENT '{time_event}' not found. Available events:\n  "
                + "\n  ".join(sorted(events))
            )
        return time_event
    matches = sorted(e for e in events if any(p in e.lower() for p in TIME_EVENT_PATTERNS))
    if len(matches) == 1:
        print(f"[time event] auto-detected '{matches[0]}'")
        return matches[0]
    print("[time event] events present in metrics logs:")
    for e in sorted(events):
        print(f"  {e}")
    if not matches:
        raise SystemExit(
            "No timing-related event found. Set TIME_EVENT at the top of the script to "
            "the event that logs per-cycle computation time."
        )
    raise SystemExit(
        "Multiple timing-related events found:\n  "
        + "\n  ".join(matches)
        + "\nSet TIME_EVENT at the top of the script to the correct one."
    )


def time_event_samples(run: Run, event: str, value_column: str | None = None) -> pd.DataFrame:
    """Per-cycle timing samples of one run: columns elapsed_sec, cycle_time.

    The numeric column holding the timing value is auto-detected per event if
    `value_column` is None (ties resolved in favour of `allocation_cost`, the
    generic value column used by all loggers).
    """
    df = pd.read_csv(run.path)
    sub = df[df["event"] == event]
    if sub.empty or "timestamp" not in sub.columns:
        return pd.DataFrame({"elapsed_sec": [], "cycle_time": []})
    if value_column is None or value_column not in sub.columns:
        best_col, best_n = None, -1.0
        for col in sub.columns:
            if col == "timestamp":
                continue
            n = float(pd.to_numeric(sub[col], errors="coerce").notna().sum())
            if col == "allocation_cost":
                n += 0.5  # tie-break: generic value column used throughout the logs
            if n > best_n:
                best_col, best_n = col, n
        value_column = best_col
    if value_column is None:
        return pd.DataFrame({"elapsed_sec": [], "cycle_time": []})
    ts = pd.to_numeric(sub["timestamp"], errors="coerce").reset_index(drop=True)
    vals = pd.to_numeric(sub[value_column], errors="coerce").reset_index(drop=True)
    ok = vals.notna() & ts.notna() & (vals > 0)
    return pd.DataFrame(
        {
            "elapsed_sec": (ts - ts.min())[ok].to_numpy(),
            "cycle_time": vals[ok].to_numpy(),
        }
    )