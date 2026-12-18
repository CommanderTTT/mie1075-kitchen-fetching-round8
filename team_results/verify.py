"""Recompute the recorded Round 8 results. Uses only the Python standard library."""
import csv
import hashlib
import math
from pathlib import Path
import re
from statistics import mean
import sys

BASE = Path(__file__).resolve().parent
FILES = {"missions.csv", "objects.csv", "pairs.csv"}
OBJECTS = ("salt_jar", "mustard_bottle", "tea_box")


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def read_tables():
    tables = {}
    for line in (BASE / "SHA256SUMS").read_text(encoding="ascii").splitlines():
        want, name = line.split("  ", 1)
        require(name in FILES and name not in tables, "Unexpected file listed in SHA256SUMS")
        path = BASE / name
        require(hashlib.sha256(path.read_bytes()).hexdigest() == want,
                "Checksum mismatch in " + name + ". Preserve LF line endings.")
        with path.open(encoding="utf-8", newline="") as f:
            tables[name] = list(csv.DictReader(f))
    require(set(tables) == FILES, "Incomplete SHA256SUMS")
    return tables


def main():
    raw = read_tables()
    missions = {row["attempt_id"]: row for row in raw["missions.csv"]}
    require(len(missions) == len(raw["missions.csv"]) == 24, "Expected 24 unique attempts")
    require(all(x["integrity_pass"] == "True" and x["physical_strict_pass"] in {"True", "False"}
                and re.fullmatch("[0-9a-f]{64}", x["receipt_sha256"]) for x in missions.values()),
            "Missing or invalid result fields")
    core = {k for k, v in missions.items() if v["scope"] == "core"}
    repeats = {k for k, v in missions.items() if v["scope"] == "repeat"}
    passed = {k for k, v in missions.items() if v["physical_strict_pass"] == "True"}
    require((len(core), len(core & passed), len(repeats), len(repeats & passed)) == (18, 17, 6, 6),
            "Unexpected mission counts")
    failure = missions[next(iter(core - passed))]
    require(failure["slot_id"] == "OBJ01" and failure["first_failing_stage"] == "PLAN_KITCHEN_GRASP",
            "Unexpected failure record")

    pairs = raw["pairs.csv"]
    require(len(pairs) == 6 and {r["repeat_attempt"] for r in pairs} == repeats
            and len({r["parent_attempt"] for r in pairs}) == 6, "Invalid repeat mapping")
    for pair in pairs:
        require(pair["parent_attempt"] in core & passed and pair["repeat_attempt"] in passed
                and all(pair[key] == "True" for key in ("same_run_seed", "settled_fixture_match", "matched_both_pass")),
                "Pair did not match")

    rows = raw["objects.csv"]
    keys = {(r["attempt_id"], r["object_class"]) for r in rows}
    require(len(rows) == 72 and keys == {(k, obj) for k in missions for obj in OBJECTS},
            "Missing or duplicated object record")
    errors = {obj: [] for obj in OBJECTS}
    for row in rows:
        if row["attempt_id"] in core & passed:
            require(all(row[field] == "True" for field in ("requested", "reached", "assessed", "accepted")),
                    "Missing acceptance in a successful core mission")
            mm = float(row["placement_error_m"]) * 1000.0
            require(math.isfinite(mm) and mm >= 0, "Invalid placement error")
            errors[row["object_class"]].append(mm)
    means = [f"{mean(errors[obj]):.2f}" for obj in OBJECTS]
    require(means == ["4.94", "7.89", "2.68"], "Unexpected mean placement errors")
    print("Recorded results only. No simulation run.")
    print(f"Core strict success: {len(core & passed)}/{len(core)} ({len(core & passed)/len(core):.2%})")
    print(f"Repeat strict success: {len(repeats & passed)}/{len(repeats)}. Matched passing pairs: {len(pairs)}/6.")
    print(f"Failed core case: {failure['slot_id']} at {failure['first_failing_stage']}")
    print("Mean placement error, successful core missions only (17 per object):")
    for obj, value in zip(OBJECTS, means):
        print(f"  {obj}: {value} mm")


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError, csv.Error) as exc:
        sys.exit("Check failed: " + str(exc))
