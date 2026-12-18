#!/usr/bin/env python3
"""Draw publication-ready figures from measured offline module evidence."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def label_counts(ax, bars, counts, denominators):
    for bar, count, total in zip(bars, counts, denominators):
        ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + .025,
                f"{count}/{total}", ha="center", va="bottom", fontsize=9)


def plot(task, output):
    loc_path = task / "models/localization_replay_svm_v1/fixed_rule_comparison.json"
    loc = json.loads(loc_path.read_text())["results"]
    images = output / "figures"
    data = output / "data"
    images.mkdir(parents=True, exist_ok=True)
    data.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(1, 3, figsize=(12.1, 3.8), layout="constrained")
    rows = []
    colors = ["#74859b", "#9aa9b5", "#19677b"]
    methods = ("fixed_residual", "rbf_svm")
    rates, nums, denoms = [], [], []
    for metric, label, denom in (("good_rejected", "Good rejected", "good"),
                                 ("bad_accepted", "Bad accepted", "bad")):
        for method in methods:
            result = loc[f"transit/{method}"]
            top, bottom = result[metric], result[denom]
            nums.append(top)
            denoms.append(bottom)
            rates.append(top / bottom)
            rows.append(("A", "transit", method, label, top, bottom,
                         str(loc_path.relative_to(task))))
    bars = axes[0].bar([0, .31, 1, 1.31], rates, width=.28,
                       color=[colors[0], colors[2]] * 2)
    label_counts(axes[0], bars, nums, denoms)
    axes[0].set_xticks([.155, 1.155], ["Good rejected", "Bad accepted"])
    axes[0].set_ylabel("Fraction of relevant observations")
    axes[0].set_title("Localization reliability", loc="left")
    axes[0].legend([bars[0], bars[1]], ["Residual rule", "RBF-SVM"], frameon=False, loc="upper right")
    for ax, task_kind, axis, name_list in (
        (axes[1], "grasp", "B", [("f3_seed_order", "Seed order"), ("learned_ranking", "Learned")]),
        (axes[2], "base", "C", [("fixed_pose", "Fixed"), ("deterministic_geometry", "Geometry"),
                               ("learned_ranking", "Learned")]),
    ):
        path = task / f"experiments/development/{task_kind}_ik_replay/summary.json"
        summary = json.loads(path.read_text())["summary"]
        nums, denoms = [], []
        for name, label in name_list:
            r = summary[name]
            top, bottom = r["first_candidate_ik_passes"], r["pools"]
            nums.append(top)
            denoms.append(bottom)
            rows.append((axis, "offline_ik", name, "first candidate IK pass", top, bottom,
                         str(path.relative_to(task))))
        bars = ax.bar([label for _, label in name_list],
                      [k / n for k, n in zip(nums, denoms)], width=.54,
                      color=[colors[0], colors[2]] if task_kind == "grasp" else colors)
        label_counts(ax, bars, nums, denoms)
        ax.set_ylabel("Fraction of candidate pools")
        ax.set_title("Grasp seed ranking" if task_kind == "grasp" else "Manipulation base pose", loc="left")
    for ax in axes:
        ax.set_ylim(0., 1.02)
        ax.spines[["top", "right"]].set_visible(False)
        ax.yaxis.grid(True, color="#e2e7ed")
        ax.set_axisbelow(True)
    fig.savefig(images / "offline_replay_comparisons.png", dpi=300)
    fig.savefig(images / "offline_replay_comparisons.pdf")
    with (data / "offline_replay_comparisons_source.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("panel", "scope", "method", "metric", "numerator", "denominator", "evidence"))
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    plot(args.task.resolve(), args.output.resolve())
