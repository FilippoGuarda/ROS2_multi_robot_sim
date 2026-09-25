#!/usr/bin/env python3
"""
Benchmark analysis for graph (topological) vs metric (grid A*) task allocation.

Answers:
  1. Rank correlation (Spearman/Kendall) between topological and grid distances.
  2. Allocation cost deviation caused by ranking changes.
  3. Influence of robot/task clustering on allocation divergence.
  4. Variance, min/max of cost difference and Hausdorff distance.
  5. Percentage increase of graph cost w.r.t. metric cost.
  6. Percentage reduction in allocation computation time (graph vs metric).

Usage:
    python3 analyze_allocation_benchmark.py \
        --comparison allocation_comparison.csv \
        --batches batch_statistics.csv \
        --output-dir output
"""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import stats


def analyze(comparison_csv: str, batches_csv: str, output_dir: str):
    comp = pd.read_csv(comparison_csv)
    batch = pd.read_csv(batches_csv)
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)

    g = comp["graph_predicted_cost"]
    m = comp["metric_predicted_cost"]
    cd = comp["cost_difference_metric_minus_graph"]
    gt = comp["graph_allocation_time_ms"]
    mt = comp["metric_allocation_time_ms"]

    # Percentage increase of graph cost w.r.t. metric
    comp["pct_cost_increase"] = (g - m) / m * 100.0
    # Computation time reduction: (metric - graph) / metric * 100
    comp["time_reduction"] = (mt - gt) / mt * 100.0
    pct = comp["pct_cost_increase"]
    tr = comp["time_reduction"]

    report = {}

    # ------------------------------------------------------------------
    # 1. Rank correlation between topological and grid distances
    # ------------------------------------------------------------------
    rho, rho_p = stats.spearmanr(g, m)
    tau, tau_p = stats.kendalltau(g, m)
    per_batch_rho = {
        b: stats.spearmanr(d["graph_predicted_cost"],
                           d["metric_predicted_cost"])[0]
        for b, d in comp.groupby("batch_id")
    }
    report["rank_correlation"] = {
        "spearman_rho": rho, "spearman_p": rho_p,
        "kendall_tau": tau, "kendall_p": tau_p,
        "per_batch_rho_mean": float(np.mean(list(per_batch_rho.values()))),
        "per_batch_rho_std": float(np.std(list(per_batch_rho.values()), ddof=1)),
        "per_batch_rho_min": float(np.min(list(per_batch_rho.values()))),
        "per_batch_rho_max": float(np.max(list(per_batch_rho.values()))),
    }

    # ------------------------------------------------------------------
    # 2. Cost deviation caused by ranking changes
    # ------------------------------------------------------------------
    comp["assignment_changed"] = comp["graph_robot_id"] != comp["metric_robot_id"]
    comp["abs_cost_diff"] = comp["cost_difference_metric_minus_graph"].abs()
    changed = comp[comp["assignment_changed"]]
    same = comp[~comp["assignment_changed"]]
    t_stat, t_p = stats.ttest_ind(changed["abs_cost_diff"],
                                  same["abs_cost_diff"], equal_var=False)
    mw_p = stats.mannwhitneyu(changed["abs_cost_diff"],
                              same["abs_cost_diff"])[1]
    report["ranking_changes"] = {
        "tasks_total": len(comp),
        "tasks_with_changed_assignment": int(comp["assignment_changed"].sum()),
        "change_rate": float(comp["assignment_changed"].mean()),
        "abs_cost_diff_when_changed_mean": float(changed["abs_cost_diff"].mean()),
        "abs_cost_diff_when_changed_median": float(changed["abs_cost_diff"].median()),
        "abs_cost_diff_when_same_mean": float(same["abs_cost_diff"].mean()),
        "abs_cost_diff_when_same_median": float(same["abs_cost_diff"].median()),
        "welch_t": float(t_stat), "welch_p": float(t_p),
        "mannwhitney_p": float(mw_p),
    }

    # Per-batch disagreement rate
    dis = comp.groupby("batch_id").agg(
        disagreement_rate=("assignment_changed", "mean"),
        abs_cost_diff_mean=("abs_cost_diff", "mean"),
    )
    bb = batch.set_index("batch_id").join(dis)

    # ------------------------------------------------------------------
    # 3. Clustering influence (position variance -> allocation divergence)
    # ------------------------------------------------------------------
    clustering = {}
    for x_col, x_label in [
        ("robot_position_weighted_variance", "robot"),
        ("task_position_weighted_variance", "task"),
    ]:
        for y_col, y_label in [
            ("disagreement_rate", "disagreement_rate"),
            ("abs_cost_diff_mean", "abs_cost_diff"),
            ("cost_diff_avg", "signed_cost_diff"),
            ("hausdorff_avg", "hausdorff"),
        ]:
            r, p = stats.spearmanr(bb[x_col], bb[y_col])
            slope = float(np.polyfit(bb[x_col], bb[y_col], 1)[0])
            clustering[f"{x_label}_variance_to_{y_label}"] = {
                "spearman_rho": float(r), "p_value": float(p), "ols_slope": slope,
            }
    report["clustering_influence"] = clustering

    # ------------------------------------------------------------------
    # 4. Descriptive statistics
    # ------------------------------------------------------------------
    cda = batch["cost_diff_avg"]
    report["descriptive"] = {
        "cost_diff_task": {
            "mean": cd.mean(), "variance": cd.var(ddof=1),
            "min": cd.min(), "max": cd.max(), "n": len(cd),
        },
        "cost_diff_batch_avg": {
            "mean": cda.mean(), "variance": cda.var(ddof=1),
            "min": cda.min(), "max": cda.max(), "n": len(cda),
        },
        "cost_diff_batch_extremes": {
            "min_of_cost_diff_min": batch["cost_diff_min"].min(),
            "max_of_cost_diff_max": batch["cost_diff_max"].max(),
        },
        "hausdorff": {
            col: {
                "mean": batch[col].mean(),
                "variance": batch[col].var(ddof=1),
                "min": batch[col].min(),
                "max": batch[col].max(),
            }
            for col in ["hausdorff_avg", "hausdorff_min", "hausdorff_max"]
        },
        "hausdorff_pooled_range": [
            batch["hausdorff_min"].min(), batch["hausdorff_max"].max()
        ],
        "robot_position_variance": {
            "mean": batch["robot_position_weighted_variance"].mean(),
            "variance": batch["robot_position_weighted_variance"].var(ddof=1),
            "min": batch["robot_position_weighted_variance"].min(),
            "max": batch["robot_position_weighted_variance"].max(),
        },
        "task_position_variance": {
            "mean": batch["task_position_weighted_variance"].mean(),
            "variance": batch["task_position_weighted_variance"].var(ddof=1),
            "min": batch["task_position_weighted_variance"].min(),
            "max": batch["task_position_weighted_variance"].max(),
        },
    }

    # ------------------------------------------------------------------
    # 5. Graph cost increase w.r.t. metric
    # ------------------------------------------------------------------
    report["cost_increase_and_time"] = {
        "pct_cost_increase_task": {
            "mean": pct.mean(), "std": pct.std(ddof=1),
            "median": pct.median(), "min": pct.min(), "max": pct.max(),
            "n": len(pct),
            "tasks_graph_gt_metric": int((g > m).sum()),
            "pct_tasks_graph_gt_metric": float((g > m).mean()),
            "tasks_graph_lt_metric": int((g < m).sum()),
            "pct_tasks_graph_lt_metric": float((g < m).mean()),
        },
        "pct_cost_increase_batch": {
            "mean": comp.groupby("batch_id")["pct_cost_increase"].mean().mean(),
            "std": comp.groupby("batch_id")["pct_cost_increase"].mean().std(ddof=1),
            "min": comp.groupby("batch_id")["pct_cost_increase"].mean().min(),
            "max": comp.groupby("batch_id")["pct_cost_increase"].mean().max(),
            "n": len(batch),
        },
        "time_reduction_task": {
            "mean": tr.mean(), "std": tr.std(ddof=1),
            "median": tr.median(), "min": tr.min(), "max": tr.max(),
            "n": len(tr),
            "tasks_graph_faster": int((gt < mt).sum()),
            "pct_tasks_graph_faster": float((gt < mt).mean()),
        },
        "time_reduction_batch": {
            "mean": comp.groupby("batch_id")["time_reduction"].mean().mean(),
            "std": comp.groupby("batch_id")["time_reduction"].mean().std(ddof=1),
            "min": comp.groupby("batch_id")["time_reduction"].mean().min(),
            "max": comp.groupby("batch_id")["time_reduction"].mean().max(),
            "n": len(batch),
        },
    }

    # ------------------------------------------------------------------
    # Outputs
    # ------------------------------------------------------------------
    pd.DataFrame({
        "batch_id": list(per_batch_rho.keys()),
        "spearman_rho": list(per_batch_rho.values()),
        "disagreement_rate": dis["disagreement_rate"].reindex(
            list(per_batch_rho.keys())).values,
        "abs_cost_diff_mean": dis["abs_cost_diff_mean"].reindex(
            list(per_batch_rho.keys())).values,
        "mean_pct_cost_increase": comp.groupby("batch_id")["pct_cost_increase"]
            .mean().reindex(list(per_batch_rho.keys())).values,
        "mean_time_reduction": comp.groupby("batch_id")["time_reduction"]
            .mean().reindex(list(per_batch_rho.keys())).values,
    }).to_csv(out / "per_batch_analysis.csv", index=False)

    flat = {}
    for section, content in report.items():
        if isinstance(content, dict):
            for k, v in content.items():
                if isinstance(v, dict):
                    for kk, vv in v.items():
                        flat[f"{section}.{k}.{kk}"] = vv
                else:
                    flat[f"{section}.{k}"] = v
    pd.Series(flat).to_csv(out / "summary_statistics.csv", header=False)

    # Print summary
    print("== Rank correlation (topological vs grid distances) ==")
    print(f"Spearman rho = {rho:.4f} (p = {rho_p:.2e}), "
          f"Kendall tau = {tau:.4f} (p = {tau_p:.2e})")
    print(f"Per-batch rho: mean = {report['rank_correlation']['per_batch_rho_mean']:.4f} "
          f"(std {report['rank_correlation']['per_batch_rho_std']:.4f})")

    print("\n== Cost deviation from ranking changes ==")
    r = report["ranking_changes"]
    print(f"Assignment changed in {r['tasks_with_changed_assignment']}/{r['tasks_total']} "
          f"tasks ({100 * r['change_rate']:.1f}%)")
    print(f"|cost diff| changed: mean = {r['abs_cost_diff_when_changed_mean']:.3f}; "
          f"same: mean = {r['abs_cost_diff_when_same_mean']:.3f} "
          f"(Welch p = {r['welch_p']:.2e})")

    print("\n== Clustering influence (Spearman rho, p) ==")
    for key, v in clustering.items():
        print(f"{key}: rho = {v['spearman_rho']:+.4f} (p = {v['p_value']:.4f}), "
              f"slope = {v['ols_slope']:+.6f}")

    print("\n== Descriptive statistics ==")
    d = report["descriptive"]
    print(f"Cost difference (task): mean = {d['cost_diff_task']['mean']:.4f}, "
          f"var = {d['cost_diff_task']['variance']:.4f}, "
          f"[{d['cost_diff_task']['min']:.4f}, {d['cost_diff_task']['max']:.4f}]")
    print(f"Hausdorff (batch avg): mean = {d['hausdorff']['hausdorff_avg']['mean']:.4f}, "
          f"var = {d['hausdorff']['hausdorff_avg']['variance']:.4f}")
    print(f"Hausdorff pooled range: [{d['hausdorff_pooled_range'][0]:.4f}, "
          f"{d['hausdorff_pooled_range'][1]:.4f}]")

    print("\n== Graph cost increase w.r.t. metric ==")
    c = report["cost_increase_and_time"]
    print(f"Per task (n={c['pct_cost_increase_task']['n']}): "
          f"mean = {c['pct_cost_increase_task']['mean']:.2f}%, "
          f"std = {c['pct_cost_increase_task']['std']:.2f}%, "
          f"median = {c['pct_cost_increase_task']['median']:.2f}%")
    print(f"  Graph > metric in {c['pct_cost_increase_task']['tasks_graph_gt_metric']}/{c['pct_cost_increase_task']['n']} "
          f"tasks ({100 * c['pct_cost_increase_task']['pct_tasks_graph_gt_metric']:.1f}%)")
    print(f"Per batch (n={c['pct_cost_increase_batch']['n']}): "
          f"mean = {c['pct_cost_increase_batch']['mean']:.2f}%, "
          f"std = {c['pct_cost_increase_batch']['std']:.2f}%, "
          f"range [{c['pct_cost_increase_batch']['min']:.2f}%, {c['pct_cost_increase_batch']['max']:.2f}%]")

    print("\n== Graph allocation time reduction vs metric ==")
    print(f"Per task (n={c['time_reduction_task']['n']}): "
          f"mean = {c['time_reduction_task']['mean']:.2f}%, "
          f"std = {c['time_reduction_task']['std']:.2f}%, "
          f"median = {c['time_reduction_task']['median']:.2f}%")
    print(f"  Graph faster in {c['time_reduction_task']['tasks_graph_faster']}/{c['time_reduction_task']['n']} "
          f"tasks ({100 * c['time_reduction_task']['pct_tasks_graph_faster']:.1f}%)")
    print(f"Per batch (n={c['time_reduction_batch']['n']}): "
          f"mean = {c['time_reduction_batch']['mean']:.2f}%, "
          f"std = {c['time_reduction_batch']['std']:.2f}%, "
          f"range [{c['time_reduction_batch']['min']:.2f}%, {c['time_reduction_batch']['max']:.2f}%]")

    return report


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--comparison", default="allocation_comparison.csv")
    ap.add_argument("--batches", default="batch_statistics.csv")
    ap.add_argument("--output-dir", default="output")
    args = ap.parse_args()
    analyze(args.comparison, args.batches, args.output_dir)