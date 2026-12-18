#!/usr/bin/env python3
"""Audit paired source timestamps and camera geometry in preserved mission recordings."""
from bisect import bisect_left
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def journal(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def pose_xyyaw(position, orientation):
    q = [orientation.get(axis, 0.) for axis in "xyzw"]
    return (float(position.get("x", 0.)), float(position.get("y", 0.)),
            float(Rotation.from_quat(q).as_euler("xyz")[2]))


def truth_samples(path):
    timestamps, poses = [], []
    for row in journal(path):
        robot = next((o for o in row["poses"] if o["name"] == "mobile_manipulator"), None)
        if robot is None:
            continue
        timestamps.append(row["source_sim"])
        poses.append(pose_xyyaw(robot["position"], robot["orientation"]))
    if not timestamps or any(a > b for a, b in zip(timestamps, timestamps[1:])):
        raise ValueError("Missing or nonmonotonic Gazebo pose timestamps")
    return timestamps, poses


def roundtrip_error(depth, k, base_from_optical):
    good = np.argwhere(np.isfinite(depth) & (depth > .1) & (depth < 3.))
    if len(good) == 0:
        return None
    v, u = good[::max(1, len(good) // 128)].T
    z = depth[v, u]
    optical = np.c_[(u-k[2]) * z / k[0], (v-k[5]) * z / k[4], z, np.ones(len(z))]
    robot = optical @ base_from_optical.T
    back = (robot @ np.linalg.inv(base_from_optical).T)[:, :3]
    uv = back[:, :2] / back[:, 2, None] * k[[0, 4]] + k[[2, 5]]
    return float(np.max(np.abs(uv - np.c_[u, v])))


def run(session, output):
    poses_path = session / "continuous_journal/poses.jsonl"
    stamps, poses = truth_samples(poses_path)
    rows = []
    for obs in journal(session / "continuous_journal/tf_snapshots.jsonl"):
        estimate = obs["transforms"].get("map<-base_footprint")
        if not estimate:
            continue
        header = estimate["header"]
        stamp = header["stamp"]["sec"] + header["stamp"]["nanosec"] / 1e9
        i = bisect_left(stamps, stamp)
        picks = [j for j in (i - 1, i) if 0 <= j < len(stamps)]
        j = min(picks, key=lambda index: abs(stamps[index] - stamp))
        delta = abs(stamps[j] - stamp)
        t = estimate["transform"]
        x, y, yaw = pose_xyyaw(t["translation"], t["rotation"])
        wx, wy, wyaw = poses[j]
        eligible = delta <= .025
        rows.append(dict(
            tf_stamp_sim_s=stamp, world_stamp_sim_s=stamps[j], time_gap_s=delta,
            matched_25ms=int(eligible), map_x_m=x, map_y_m=y, map_yaw_rad=yaw,
            world_x_m=wx, world_y_m=wy, world_yaw_rad=wyaw,
            position_error_m=math.hypot(x-wx, y-wy) if eligible else None,
            heading_error_rad=abs(math.remainder(yaw-wyaw, math.tau)) if eligible else None,
        ))
    if not rows:
        raise RuntimeError("No map/base transform observations were recorded")
    output.mkdir()
    with (output / "matched_base_observations.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    camera = []
    for file in sorted((session / "frames").glob("*.json")):
        metadata = json.loads(file.read_text())
        if not (metadata.get("success") and metadata.get("request_id")):
            continue
        with np.load(file.with_suffix(".npz"), allow_pickle=False) as capture:
            image, depth, k, transform = (capture[x] for x in ("rgb", "depth", "k", "transform"))
            camera.append(dict(
                frame=file.stem, object_class=metadata["requested_class"],
                dimensions=list(image.shape[:2]), same_dimensions=image.shape[:2] == depth.shape,
                equal_stamps=metadata.get("rgb_stamp") == metadata.get("depth_stamp"),
                frame_optical=metadata.get("camera_info_frame"), k=k.tolist(),
                rotation_det=float(np.linalg.det(transform[:3,:3])),
                backprojection_roundtrip_px=roundtrip_error(depth, k, transform),
            ))
    matched = [row for row in rows if row["matched_25ms"]]
    summary = dict(
        source_session=str(session), total_tf_samples=len(rows), matched_within_25ms=len(matched),
        max_position_error_m=max((x["position_error_m"] for x in matched), default=None),
        max_heading_error_rad=max((x["heading_error_rad"] for x in matched), default=None),
        camera_checks=camera,
        caveat="World/map identity follows the checked kitchen layout. TF error is conditional on "
               "source-time matches. Camera roundtrip checks numerical conventions, not external registration accuracy.",
    )
    (output / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    run(args.session, args.output)
