#!/usr/bin/env python3
"""Independent initial-condition and matched-fixture checks for fresh missions."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

# Confirm these with settled fixture pilots before an EXPERIMENT_LOCK is written.
DEFAULT_TOLERANCES = dict(robot_xy_m=.05, robot_yaw_rad=.05, object_xy_m=.008,
                          object_z_m=.005, object_yaw_rad=.0262, object_tilt_deg=1.5,
                          source_gap_sim_s=.025)
CLASSES = ("salt_jar", "mustard_bottle", "tea_box")


def observed_pose(entities, name):
    found = [item for item in entities if item["name"] == name]
    if len(found) != 1:
        raise ValueError(f"Expected exactly one physical instance of {name}")
    item = found[0]
    q = [item["orientation"].get(axis, 0.) for axis in "xyzw"]
    r = Rotation.from_quat(q)
    pos = [item["position"].get(axis, 0.) for axis in "xyz"]
    return dict(xyz=pos, yaw_rad=float(r.as_euler("xyz")[2]),
                tilt_deg=math.degrees(math.acos(np.clip(r.as_matrix()[2, 2], -1., 1.))),
                entity_id=item["id"])


def evaluate_initial(case, robot_ready_sim_s, pose_stream, tolerances=DEFAULT_TOLERANCES):
    """Measure actual poses at the acknowledged, pre-motion readiness event."""
    closest = min(pose_stream, key=lambda row: abs(row["source_sim"] - robot_ready_sim_s),
                  default=None)
    if closest is None:
        raise ValueError("No independent physical pose samples")
    measured = {name: observed_pose(closest["poses"], name) for name in
                ("mobile_manipulator", *CLASSES)}
    start = case["robot_start_map"]
    base = measured["mobile_manipulator"]
    base_error = dict(xy_m=math.dist(base["xyz"][:2], start[:2]),
                      yaw_rad=abs(math.remainder(base["yaw_rad"] - start[2], math.tau)))
    checks = {
        "matched_timestamp": abs(robot_ready_sim_s - closest["source_sim"])
        <= tolerances["source_gap_sim_s"],
        "robot_settled_xy": base_error["xy_m"] <= tolerances["robot_xy_m"],
        "robot_settled_heading": base_error["yaw_rad"] <= tolerances["robot_yaw_rad"],
    }
    errors = {}
    for name in CLASSES:
        observed = measured[name]
        reference = case["object_spawn_world"][name]
        errors[name] = dict(xy_m=math.dist(observed["xyz"][:2], reference[:2]),
                            z_m=abs(observed["xyz"][2] - reference[2]),
                            yaw_rad=abs(math.remainder(observed["yaw_rad"] - reference[5], math.tau)),
                            tilt_deg=observed["tilt_deg"])
        checks[f"{name}_settled"] = all(errors[name][key] <= tolerances[f"object_{key}"]
                                        for key in errors[name])
    return dict(scenario_id=case["scenario_id"], passed=all(checks.values()),
                checks=checks, settled=measured, base_error=base_error, object_errors=errors,
                world_source_sim_s=closest["source_sim"], robot_ready_sim_s=robot_ready_sim_s,
                tolerances=tolerances)


def compare_initial(a, b, tolerances=DEFAULT_TOLERANCES):
    if a["scenario_id"] != b["scenario_id"]:
        raise ValueError("Paired trials must share a scenario")
    differences = {}
    for name, first in a["settled"].items():
        second = b["settled"][name]
        xy = math.dist(first["xyz"][:2], second["xyz"][:2])
        yaw = abs(math.remainder(first["yaw_rad"] - second["yaw_rad"], math.tau))
        z = abs(first["xyz"][2] - second["xyz"][2])
        category = "robot" if name == "mobile_manipulator" else "object"
        passes = (xy <= tolerances[f"{category}_xy_m"] and yaw <= tolerances[f"{category}_yaw_rad"]
                  and (category == "robot" or z <= tolerances["object_z_m"]))
        differences[name] = dict(xy_m=xy, yaw_rad=yaw, z_m=z, passed=passes)
    return dict(passed=a["passed"] and b["passed"] and all(d["passed"] for d in differences.values()),
                scenario_id=a["scenario_id"], settled_pose_differences=differences)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", type=Path, required=True)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    case = json.loads(args.case.read_text())
    with (args.session / "continuous_events.jsonl").open() as stream:
        events = (json.loads(line) for line in stream)
        initial = next((row for row in events if row["event"] == "initial_state"), None)
    if initial is None:
        result = dict(scenario_id=case["scenario_id"], passed=False,
                      reason="Mission provided no initial_state evidence")
    else:
        pose_path = args.session / "continuous_journal/poses.jsonl"
        if not pose_path.is_file():
            result = dict(scenario_id=case["scenario_id"], passed=False,
                          reason="Independent pose journal unavailable")
        else:
            with pose_path.open() as stream:
                result = evaluate_initial(case, initial["sim"], (json.loads(line) for line in stream))
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")
