#!/usr/bin/env python3
"""Compare classifier and fixed residual rules on the same saved source-stamped observations."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path


def run(records, predictions, output):
    with predictions.open(newline="") as stream:
        learned = {row["sample_id"]: row for row in csv.DictReader(stream) if row["split"] == "test"}
    with records.open(newline="") as stream:
        rows = [row for row in csv.DictReader(stream) if row["sample_id"] in learned]
    results = {}
    for scope in ("all", "transit", "dock"):
        selected = [row for row in rows if scope == "all" or scope ==
                    ("dock" if "PRECISION_" in row["stage"] else "transit")]
        if not selected:
            continue
        rules = {
            "fixed_residual": lambda r: float(r["residual_median_m"]) <= .018 and float(r["inlier_fraction"]) >= .85,
            "rbf_svm": lambda r: learned[r["sample_id"]]["accepted"] == "1",
        }
        for name, rule in rules.items():
            matrix = Counter((int(row["label"]), int(rule(row))) for row in selected)
            accepted = [row for row in selected if rule(row)]
            results[f"{scope}/{name}"] = dict(
                observations=len(selected), configuration_groups=len({row["group_id"] for row in selected}),
                good=len([row for row in selected if row["label"] == "1"]),
                bad=len([row for row in selected if row["label"] == "0"]),
                bad_accepted=matrix[0, 1], good_rejected=matrix[1, 0], accepted=len(accepted),
                mean_accepted_error_m=(sum(float(row["xy_error_m"]) for row in accepted) / len(accepted)
                                       if accepted else None),
            )
    with output.open("x") as stream:
        json.dump(dict(scope="offline historical replay; correlated observations; no recovery tested",
                       results=results), stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records", type=Path, required=True)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    options = parser.parse_args()
    run(options.records, options.predictions, options.output)
