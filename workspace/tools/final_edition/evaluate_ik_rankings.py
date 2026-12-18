#!/usr/bin/env python3
"""Compare alternative rankings on identical held-out offline IK candidate pools."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path


def evaluate(records, predictions, kind, output):
    with predictions.open(newline="") as stream:
        scores = {row["sample_id"]: float(row["score"]) for row in csv.DictReader(stream)
                  if row["split"] == "test"}
    pools = defaultdict(list)
    with records.open(newline="") as stream:
        for row in csv.DictReader(stream):
            sample = row["sample_id"]
            if sample in scores:
                pool, candidate = sample.rsplit(":", 1)
                pools[pool].append(dict(row, candidate=int(candidate), score=scores[sample]))
    rows = []
    for pool, candidates in sorted(pools.items()):
        if kind == "grasp":
            fixed = sorted(candidates, key=lambda row: row["candidate"])
            controls = {"f3_seed_order": fixed}
        else:
            fixed = [row for row in candidates if row["candidate"] == 0]
            deterministic = sorted(candidates, key=lambda r: (
                abs(float(r["target_forward_m"]) - .82)
                + abs(float(r["target_left_m"]))
                + .25 * float(r["approach_displacement_m"]), r["candidate"]))
            controls = {"fixed_pose": fixed, "deterministic_geometry": deterministic}
        ranked = sorted(candidates, key=lambda row: (-row["score"], row["candidate"]))
        for method, order in dict(controls, learned_ranking=ranked).items():
            first_index = next((i for i, row in enumerate(order) if int(row["label"])), None)
            rows.append(dict(pool=pool, configuration_group=candidates[0]["group_id"],
                             method=method, pool_candidates=len(candidates),
                             candidate_coverage=int(any(int(row["label"]) for row in candidates)),
                             first_candidate=order[0]["candidate"],
                             first_candidate_ik_pass=int(order[0]["label"]),
                             evaluated_candidates=(first_index + 1 if first_index is not None else len(order)),
                             any_ik_pass=int(first_index is not None)))
    if not rows:
        raise RuntimeError("No held-out candidate pools")
    output.mkdir()
    with (output / "heldout_candidate_pools.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {}
    for method in sorted({row["method"] for row in rows}):
        trials = [row for row in rows if row["method"] == method]
        summary[method] = dict(
            pools=len(trials), groups=len({r["configuration_group"] for r in trials}),
            first_candidate_ik_passes=sum(r["first_candidate_ik_pass"] for r in trials),
            pools_with_any_ik_pass=sum(r["any_ik_pass"] for r in trials),
            pools_with_coverage=sum(r["candidate_coverage"] for r in trials),
            mean_candidate_checks=sum(r["evaluated_candidates"] for r in trials) / len(trials),
        )
    (output / "summary.json").write_text(json.dumps(dict(
        scope="joint-limited IK replay only, no collision, controller or physical task evaluation",
        summary=summary,
    ), indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records", type=Path, required=True)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--kind", choices=("grasp", "base"), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    evaluate(args.records, args.predictions, args.kind, args.output)
