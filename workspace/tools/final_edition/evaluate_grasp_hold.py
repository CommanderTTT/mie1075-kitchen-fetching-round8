#!/usr/bin/env python3
"""Independently score one short grasp, lift and hold from source-stamped Gazebo data."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def bottom_and_center(entity, spec):
    """Evaluate the support projection of the upright-object conservative primitive."""
    orient = Rotation.from_quat([entity["orientation"].get(axis, 0.) for axis in "xyzw"])
    center = np.array([entity["position"].get(axis, 0.) for axis in "xyz"])
    vertical = orient.as_matrix()[2]
    if spec.get("shape") == "box":
        half_widths = [spec["width"]/2, spec["depth"]/2, spec["height"]/2]
        extent = np.abs(vertical) @ half_widths
    else:
        extent = abs(vertical[2])*spec["height"]/2 + np.linalg.norm(vertical[:2])*spec["radius"]
    return center[2]-extent, center.tolist()


def evaluate(output, target):
    raw = Path(json.loads((output / "session.json").read_text())["session"])
    events = list(rows(raw / "continuous_events.jsonl"))
    pos = list(rows(raw / "continuous_journal/poses.jsonl"))
    specs = json.loads((ROOT / "src/perception_stage2/perception_stage2/kitchen_objects.json").read_text())
    result = next((event for event in events if event["event"] == "action_result"), {})
    close = next((e for e in events if e["event"] == "bt_feedback" and e.get("step") == "CLOSE"), {})
    lift = next((e for e in events if e["event"] == "bt_feedback" and e.get("step") == "LIFT"), {})
    bottom = []
    for point in pos:
        entity = next((entity for entity in point["poses"] if entity["name"] == target), None)
        if entity:
            lower, center = bottom_and_center(entity, specs["objects"][target])
            bottom.append((point["source_sim"], float(lower), center))
    held = [item for item in bottom if item[0] >= result.get("sim", float("inf"))]
    finger_stamps = {"left": [], "right": []}
    paired_fingers = False
    contact_path = raw / "continuous_journal/contacts.jsonl"
    for row in rows(contact_path) if contact_path.is_file() else ():
        if row["class"] != target:
            continue
        packet_stamp = row["msg"].get("header", {}).get("stamp")
        if packet_stamp is None:
            continue
        # Gazebo's protobuf JSON serializes int64 seconds as decimal strings.
        source_sim = int(packet_stamp.get("sec", 0)) + int(packet_stamp.get("nsec", 0)) / 1e9
        if not close.get("sim", float("inf")) <= source_sim <= result.get("sim", float("inf")):
            continue
        packet_fingers = set()
        for contact in row["msg"].get("contact", []):
            names = [contact.get(key, {}).get("name", "") for key in ("collision1", "collision2")]
            if not any(name.startswith(target+"::") for name in names):
                continue
            packet_fingers.update(side for side in ("left", "right")
                                  if any(f"finger_{side}" in name for name in names))
        for side in packet_fingers:
            finger_stamps[side].append(source_sim)
            other = finger_stamps["right" if side == "left" else "left"]
            if other and abs(other[-1]-source_sim) <= .025:
                paired_fingers=True
    maximum_hold_gap = max((b[0]-a[0] for a,b in zip(held,held[1:])),default=None)
    connected = [json.loads(path.read_text()) for path in sorted(raw.glob("kitchen_connected_*.json"))]
    plans = [record for record in connected if record.get("class") == target]
    decision = plans[-1] if plans else {}
    checks = dict(candidate_connected_plan=bool(decision.get("passed")),
                  physical_execution_attempted=bool(close), lift_started=bool(lift),
                  both_fingers_observed=all(finger_stamps.values()),
                  source_time_bilateral_contact=paired_fingers,
                  robot_action_completed=bool(result.get("success")),
                  observed_lift_ge_100mm=bool(bottom) and max(v[1] for v in bottom) >= .7,
                  held_for_10_sim_s=bool(held) and held[-1][0]-held[0][0] >= 10.,
                  hold_pose_coverage=maximum_hold_gap is not None and maximum_hold_gap<=.10,
                  kept_above_pickup_by_100mm=bool(held) and min(v[1] for v in held) >= .7,
                  no_evaluator_abort=not (raw / "evaluation_abort.json").exists())
    capture=raw / "pose_capture_result.json"
    evidence_available=bool(bottom) and capture.is_file() and bool(json.loads(capture.read_text()).get("finalized"))
    contact_evidence_available=contact_path.is_file() and contact_path.stat().st_size>0
    if result.get("success") and (maximum_hold_gap is None or maximum_hold_gap>.10):
        evidence_available=False
    return dict(target=target, passed=all(checks.values()), checks=checks,
                verifier_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                sample_unit="one focused physical candidate execution",
                independent_pose_available=evidence_available,
                physical_label_eligible=bool(close) and evidence_available and contact_evidence_available,
                hold_maximum_pose_gap_sim_s=maximum_hold_gap,
                source_contact_comparison_window_s=.025,
                finger_contact_sample_counts={side:len(stamps) for side,stamps in finger_stamps.items()},
                candidate_order=decision.get("ranking", {}),
                selected_candidate=decision.get("selected_candidate_id"),
                min_hold_bottom_m=min((v[1] for v in held),default=None),
                max_bottom_m=max((v[1] for v in bottom), default=None),
                held_duration_sim_s=held[-1][0]-held[0][0] if held else None,
                first_failure_reason=result.get("failure_reason"), raw=str(raw))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--target", required=True)
    args = parser.parse_args()
    result = evaluate(args.output, args.target)
    with (args.output / "grasp_hold_evaluation.json").open("x") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")
    print(json.dumps(result, indent=2))
