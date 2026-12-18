#!/usr/bin/env python3
"""Build offline labels from exact-time simulator poses; exclude evaluator inputs from features."""
from bisect import bisect_right
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

from audit_alignment import journal, pose_xyyaw, truth_samples

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/perception_stage2"))
from perception_stage2.laser_reference import static_visual_segments
from perception_stage2.localization_features import FIELDS, features, segments_from_boxes

LABEL_POLICY = "Matched <=25 ms against independent world pose. Transit <=0.20 m and <=0.12 rad; dock <=0.025 m and <=0.025 rad."


def replay(raw, output):
    metadata = json.loads((raw / "group_manifest.json").read_text())
    gazebo = ROOT / "src/mobile_manipulator_gazebo"
    geometry = json.loads((gazebo / "config/kitchen_scene.json").read_text())
    boxes = segments_from_boxes(geometry["boxes"])
    visuals, _ = static_visual_segments(gazebo / "worlds/kitchen_stage1.sdf")
    dock_map = np.concatenate((boxes, visuals))
    rows, reasons = [], Counter()
    for episode in metadata["attempts"]:
        folder = raw / episode["attempt"]
        stamps, truth = truth_samples(folder / "poses.jsonl")
        feedback = []
        timeline_file = folder / "mission_events.jsonl"
        if timeline_file.exists():
            feedback = [(row["sim"], row["step"]) for row in journal(timeline_file)
                        if row["event"] == "bt_feedback"]
        feedback_stamps = [step[0] for step in feedback]
        scans = list(journal(folder / "laser_scans.jsonl"))
        if len(scans) > 80:
            scans = [scans[i] for i in np.linspace(0, len(scans) - 1, 80, dtype=int)]
        for source in scans:
            msg = source["msg"]
            stamp = msg["header"]["stamp"]["sec"] + msg["header"]["stamp"]["nanosec"] / 1e9
            inputs = source.get("transforms", {})
            amcl = inputs.get("map<-base_footprint")
            sensor = inputs.get(f"base_footprint<-{msg['header']['frame_id']}")
            if not amcl or not sensor:
                reasons["missing source-time TF"] += 1
                continue
            j = bisect_right(stamps, stamp)
            indices = [i for i in (j - 1, j) if 0 <= i < len(stamps)]
            closest = min(indices, key=lambda i: abs(stamps[i] - stamp))
            gap = abs(stamps[closest] - stamp)
            if gap > .025:
                reasons["truth beyond 25 ms"] += 1
                continue
            step_index = bisect_right(feedback_stamps, stamp) - 1
            step = feedback[step_index][1] if step_index >= 0 else "TRANSIT"
            precision = step in ("PRECISION_PICKUP", "PRECISION_DOCK")
            a, s = amcl["transform"], sensor["transform"]
            estimate = pose_xyyaw(a["translation"], a["rotation"])
            laser = pose_xyyaw(s["translation"], s["rotation"])
            try:
                row = features(msg["ranges"], msg["angle_min"], msg["angle_increment"],
                               laser, estimate, dock_map if step == "PRECISION_DOCK" else boxes,
                               source["sim"] - stamp, step)
            except ValueError as error:
                reasons[str(error)] += 1
                continue
            world = truth[closest]
            xy_error = math.dist(world[:2], estimate[:2])
            yaw_error = abs(math.remainder(world[2] - estimate[2], math.tau))
            xy_limit, yaw_limit = (.025, .025) if precision else (.20, .12)
            rows.append(dict(sample_id=f"{episode['attempt']}:{stamp:.9f}",
                             group_id=episode["group_id"], split=episode["split"],
                             label=int(xy_error <= xy_limit and yaw_error <= yaw_limit),
                             label_definition=LABEL_POLICY, **row, source_stamp_sim_s=stamp,
                             world_stamp_sim_s=stamps[closest], xy_error_m=xy_error,
                             yaw_error_rad=yaw_error, stage=step))
    if not rows:
        raise RuntimeError(f"No aligned observations: {reasons}")
    with output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(dict(accepted_rows=len(rows), rejected=dict(reasons),
                          coverage={f"{split}/{label}": count
                                    for (split, label), count in Counter(
                                        (r["split"], r["label"]) for r in rows).items()},
                          input_features=FIELDS), indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    options = parser.parse_args()
    replay(options.inputs, options.output)
