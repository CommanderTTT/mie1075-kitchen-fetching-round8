#!/usr/bin/env python3
"""Turn a design into an explicitly approved ordered queue without opening test results."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path


def write_queue(design_path, output, pair_count, mission_wall_timeout_s, remaining_wall_budget_s):
    design = json.loads(design_path.read_text())
    cases = design["cases"][:pair_count]
    if len(cases) != pair_count or pair_count < 8:
        raise ValueError("Request eight or more predeclared paired configurations")
    counts = Counter(case["family"] for case in cases)
    expected = {"reference", "robot_only", "object_only", "combined"}
    if counts.keys() != expected or counts["combined"] < len(cases) / 2:
        raise ValueError("Prefix does not represent all families with at least half combined")
    # Profile allowance includes a conservative two minutes per reset / setup.
    cost = len(cases) * 2 * (mission_wall_timeout_s + 120)
    if cost > remaining_wall_budget_s:
        raise ValueError(f"Planned pairs require {cost}s including setup allowance")
    output.mkdir(parents=True)
    data = []
    for case in cases:
        pair_id = f"{case['scenario_id']}:{case['trial_seed']}"
        path = output / f"{case['scenario_id']}.json"
        path.write_text(json.dumps(case, indent=2) + "\n")
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        for variant in case["variant_order"]:
            data.append(dict(
                order=len(data) + 1, pair_id=pair_id, scenario_id=case["scenario_id"],
                trial_seed=case["trial_seed"], family=case["family"], variant=variant,
                input_file=path.name, input_sha256=digest, mission_timeout_s=mission_wall_timeout_s,
                phase="proposed_formal", planned_status="unlaunched",
            ))
    with (output / "proposed_attempt_order.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)
    (output / "proposed_queue.json").write_text(json.dumps(
        dict(design_sha256=hashlib.sha256(design_path.read_bytes()).hexdigest(),
             planned_missions=len(data), planned_configs=len(cases), family_counts=counts,
             planned_wall_budget_s=cost, status="requires runtime verification and experiment lock",
             sequence=data), indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pairs", type=int, required=True)
    parser.add_argument("--mission-timeout", type=int, required=True)
    parser.add_argument("--wall-budget", type=int, required=True)
    args = parser.parse_args()
    write_queue(args.design, args.output, args.pairs, args.mission_timeout, args.wall_budget)
