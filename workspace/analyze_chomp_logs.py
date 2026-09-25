#!/usr/bin/env python3
"""
Analyze multi-CHOMP vs rolling-CHOMP (cold / warm) logs for r6 under the
three task distributions (mixed, random, grouped).

Usage:
    python analyze_chomp_logs.py [--safe-dist 1.0]   # expects ./logs next to the script

Conditions (assumptions, see README at the bottom of this file):
    multi_cold    multi_chomp   / CHOMP_TIME_FULL     (cold start)
    rolling_cold  rolling_chomp / CHOMP_TIME_FULL     (cold start)
    rolling_warm  rolling_chomp / CHOMP_TIME_PARTIAL  (warm start)

"Cycles to reach optimization" = iterations_executed (parsed from `message`).
"""
import argparse
import glob
import itertools
import os
import re

import numpy as np
import pandas as pd
from scipy import stats

DISTS = ["mixed", "random", "grouped"]
SOURCES = {
    "multi_chomp": "multi_chomp_metrics_original_*.csv",
    "rolling_chomp": "rolling_chomp_metrics_ours_*.csv",
}
CONDITIONS = {
    "multi_cold": ("multi_chomp", "CHOMP_TIME_FULL"),
    "rolling_cold": ("rolling_chomp", "CHOMP_TIME_FULL"),
    "rolling_warm": ("rolling_chomp", "CHOMP_TIME_PARTIAL"),
}


def parse_msg(s):
    out = {}
    if isinstance(s, str):
        for kv in s.split(";"):
            if "=" in kv:
                k, v = kv.split("=", 1)
                out[k.strip()] = v.strip()
    return out


def load_file(path, method, dist):
    df = pd.read_csv(path)
    df["timestamp"] = pd.to_numeric(df["timestamp"], errors="coerce")
    df["allocation_cost"] = pd.to_numeric(df["allocation_cost"], errors="coerce")
    df["collision_flag"] = pd.to_numeric(df["collision_flag"], errors="coerce").fillna(0)
    run = os.path.basename(path)
    m_seed = re.search(r"_s(\d+)_", run)
    seed = int(m_seed.group(1)) if m_seed else -1

    # Safety snapshots: per timestamp, the smallest robot-to-nearest-robot distance.
    # (In MIN_DISTANCE rows the per-robot distance sits in `allocation_cost`.)
    snap = (df[df["event"] == "MIN_DISTANCE"]
            .groupby("timestamp")["allocation_cost"].min()
            .rename("fleet_min_dist").reset_index().sort_values("timestamp"))

    ev = df[df["event"].isin(["CHOMP_TIME_FULL", "CHOMP_TIME_PARTIAL"])].copy()
    kv = ev["message"].apply(parse_msg)
    ev["iterations"] = pd.to_numeric(kv.apply(lambda d: d.get("iterations")), errors="coerce")
    ev["iters_exec"] = pd.to_numeric(kv.apply(lambda d: d.get("iterations_executed")), errors="coerce")
    ev["round_trip"] = pd.to_numeric(kv.apply(lambda d: d.get("round_trip")), errors="coerce")
    ev["budget_used"] = ev["iters_exec"] / ev["iterations"]
    ev = ev.sort_values("timestamp")
    # attach the most recent safety snapshot preceding each optimization event
    ev = pd.merge_asof(ev, snap, on="timestamp", direction="backward")
    ev["method"], ev["dist"], ev["run_file"], ev["seed"] = method, dist, run, seed
    ev["run_collisions"] = df["collision_flag"].sum()
    return ev[["method", "dist", "run_file", "seed", "timestamp", "event", "iterations", "iters_exec",
               "budget_used", "duration", "round_trip", "fleet_min_dist", "collision_flag",
               "run_collisions"]], snap, run, df["collision_flag"].sum()


def cliffs_delta(a, b):
    u = stats.mannwhitneyu(a, b, alternative="two-sided").statistic
    return 2 * u / (len(a) * len(b)) - 1


def holm(p):
    p = np.asarray(p, float)
    order = np.argsort(p)
    m = len(p)
    adj = np.empty(m)
    running = 0.0
    for rank, idx in enumerate(order):
        running = max(running, (m - rank) * p[idx])
        adj[idx] = min(1.0, running)
    return adj


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--root", default=os.path.join(here, "logs"),
                    help="logs folder (default: ./logs next to this script)")
    ap.add_argument("--dists", nargs="+", default=DISTS,
                    help="distribution subfolders (default: mixed random grouped)")
    ap.add_argument("--robots", default="r6")
    ap.add_argument("--out", default=os.path.join(here, "results"))
    ap.add_argument("--safe-dist", type=float, default=None,
                    help="safety distance threshold; reports %% of snapshots below it")
    a = ap.parse_args()
    DISTS[:] = a.dists
    os.makedirs(a.out, exist_ok=True)

    events, snaps = [], []
    for method, pattern in SOURCES.items():
        for dist in DISTS:
            files = sorted(glob.glob(os.path.join(a.root, method, a.robots, dist, pattern)))
            if not files:
                print(f"[warn] no files: {method}/{a.robots}/{dist}/{pattern}")
            for f in files:
                ev, snap, run, coll = load_file(f, method, dist)
                events.append(ev)
                snap = snap.assign(method=method, dist=dist, run_file=run)
                snaps.append(snap)
    if not events:
        raise SystemExit("No log files found - check --root and folder names.")
    ev = pd.concat(events, ignore_index=True)
    snaps = pd.concat(snaps, ignore_index=True)

    # attach condition label
    ev["condition"] = None
    for cond, (m, e) in CONDITIONS.items():
        ev.loc[(ev["method"] == m) & (ev["event"] == e), "condition"] = cond
    ev = ev.dropna(subset=["condition", "iters_exec"])
    ev.to_csv(os.path.join(a.out, "events_all.csv"), index=False)

    # ---------- 1) descriptive summary ----------
    rows = []
    for (dist, cond), g in ev.groupby(["dist", "condition"]):
        m, _ = CONDITIONS[cond]
        s = snaps[(snaps["method"] == m) & (snaps["dist"] == dist)]["fleet_min_dist"].dropna()
        per_run = g.groupby("run_file")["iters_exec"].mean()
        row = dict(
            dist=dist, condition=cond, n_runs=g["run_file"].nunique(), n_events=len(g),
            iters_mean=g["iters_exec"].mean(), iters_median=g["iters_exec"].median(),
            iters_min=g["iters_exec"].min(), iters_max=g["iters_exec"].max(),
            iters_var=g["iters_exec"].var(ddof=1), iters_std=g["iters_exec"].std(ddof=1),
            run_mean_std=per_run.std(ddof=1) if len(per_run) > 1 else np.nan,
            budget_used_mean=g["budget_used"].mean(),
            pct_hit_cap=100 * (g["iters_exec"] >= g["iterations"]).mean(),
            safety_min_dist_worst=s.min(), safety_min_dist_mean=s.mean(),
            safety_min_dist_p5=s.quantile(0.05),
            collisions=g.groupby("run_file")["run_collisions"].first().sum(),
        )
        if a.safe_dist is not None:
            row["pct_snapshots_below_safe"] = 100 * (s < a.safe_dist).mean()
        rows.append(row)
    summ = pd.DataFrame(rows)
    summ.to_csv(os.path.join(a.out, "summary.csv"), index=False)

    # ---------- 2) significance tests (Mann-Whitney U, Holm-corrected) ----------
    pairs = [("multi_cold", "rolling_cold"), ("rolling_cold", "rolling_warm"),
             ("multi_cold", "rolling_warm")]
    trows = []
    for dist in DISTS:
        for c1, c2 in pairs:
            for metric in ("iters_exec", "budget_used"):
                x = ev[(ev.dist == dist) & (ev.condition == c1)][metric].dropna()
                y = ev[(ev.dist == dist) & (ev.condition == c2)][metric].dropna()
                if len(x) < 3 or len(y) < 3:
                    continue
                u = stats.mannwhitneyu(x, y, alternative="two-sided")
                trows.append(dict(dist=dist, metric=metric, A=c1, B=c2, nA=len(x), nB=len(y),
                                  medianA=x.median(), medianB=y.median(),
                                  U=u.statistic, p_raw=u.pvalue,
                                  cliffs_delta=cliffs_delta(x, y)))
    tests = pd.DataFrame(trows)
    if len(tests):
        for metric, idx in tests.groupby("metric").groups.items():
            tests.loc[idx, "p_holm"] = holm(tests.loc[idx, "p_raw"])
    tests.to_csv(os.path.join(a.out, "tests_between_conditions.csv"), index=False)

    # paired-by-seed tests on per-run means (Wilcoxon signed-rank; unit = one seed/run)
    prow = []
    for metric in ("iters_exec", "budget_used"):
        per_run = ev.groupby(["dist", "condition", "seed"])[metric].mean()
        for dist in DISTS:
            if dist not in per_run.index.get_level_values(0):
                continue
            wide = per_run.loc[dist].unstack("condition")
            for c1, c2 in pairs:
                if c1 not in wide or c2 not in wide:
                    continue
                sub = wide[[c1, c2]].dropna()
                if len(sub) < 5 or (sub[c1] - sub[c2]).abs().sum() == 0:
                    continue
                w = stats.wilcoxon(sub[c1], sub[c2])
                prow.append(dict(dist=dist, metric=metric, A=c1, B=c2, n_seeds=len(sub),
                                 meanA=sub[c1].mean(), meanB=sub[c2].mean(),
                                 mean_diff=(sub[c1] - sub[c2]).mean(),
                                 W=w.statistic, p=w.pvalue))
    paired = pd.DataFrame(prow)
    paired.to_csv(os.path.join(a.out, "tests_paired_by_seed.csv"), index=False)

    # across distributions (Kruskal-Wallis) for each condition
    krows = []
    for cond in CONDITIONS:
        groups = [ev[(ev.dist == d) & (ev.condition == cond)]["iters_exec"].dropna() for d in DISTS]
        groups = [g for g in groups if len(g) >= 3]
        if len(groups) >= 2:
            h = stats.kruskal(*groups)
            krows.append(dict(condition=cond, H=h.statistic, p=h.pvalue, n_groups=len(groups)))
    pd.DataFrame(krows).to_csv(os.path.join(a.out, "tests_across_distributions.csv"), index=False)

    # ---------- 3) Spearman: iterations vs safety distance ----------
    crow = []
    for (dist, cond), g in ev.groupby(["dist", "condition"]):
        g = g.dropna(subset=["fleet_min_dist"])
        if len(g) >= 3 and g["iters_exec"].nunique() > 1 and g["fleet_min_dist"].nunique() > 1:
            r = stats.spearmanr(g["fleet_min_dist"], g["iters_exec"])
            crow.append(dict(dist=dist, condition=cond, n=len(g), rho=r.statistic, p=r.pvalue))
    corr = pd.DataFrame(crow)
    corr.to_csv(os.path.join(a.out, "correlations_spearman.csv"), index=False)

    pd.set_option("display.width", 200, "display.max_columns", 50, "display.float_format", "{:.4g}".format)
    print("\n=== SUMMARY (iterations executed to converge + safety) ===\n", summ.to_string(index=False))
    print("\n=== Mann-Whitney U (Holm-corrected within metric) ===\n", tests.to_string(index=False))
    print("\n=== Paired by seed (Wilcoxon on per-run means) ===\n", paired.to_string(index=False))
    print("\n=== Kruskal-Wallis across distributions ===\n", pd.DataFrame(krows).to_string(index=False))
    print("\n=== Spearman rho: fleet min distance vs iterations ===\n", corr.to_string(index=False))
    print(f"\nCSV files written to: {a.out}/")


if __name__ == "__main__":
    main()

# README - assumptions to verify
# 1. "Cycles" = iterations_executed (out of `iterations`, the cap: 1000 full / 100 partial).
# 2. Cold vs warm inside rolling_chomp = CHOMP_TIME_FULL vs CHOMP_TIME_PARTIAL.
#    If your files encode warm/cold differently (run_id, filename), edit CONDITIONS/labeling.
# 3. Safety = smallest per-robot MIN_DISTANCE value at each snapshot (stored in allocation_cost
#    in MIN_DISTANCE rows) plus collision_flag counts.
# 4. rho/p = Spearman between the latest safety snapshot and iterations_executed.
# 5. Because caps differ (1000 vs 100), warm-vs-cold is also tested on budget_used = executed/cap.
# 6. Events within a run are autocorrelated; pooled p-values are optimistic. run_mean_std lets
#    you check run-to-run spread, and you can re-run the tests on per-run means if you have enough runs.
