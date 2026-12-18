#!/usr/bin/env python3
"""Check metric object positions and aligned depth against independent timestamped Gazebo poses."""
import argparse
from bisect import bisect_left
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]


def world_pose(entity):
    translation = np.array([entity["position"].get(name, 0.) for name in "xyz"])
    rotation = Rotation.from_quat([entity["orientation"].get(name, 0.) for name in "xyzw"])
    return translation, rotation


def box_depth(directions, origin, half):
    inverse = np.divide(1., directions, out=np.full_like(directions, np.inf),
                        where=abs(directions) > 1e-10)
    first = (-half - origin) * inverse
    second = (half - origin) * inverse
    near = np.max(np.minimum(first, second), axis=1)
    far = np.min(np.maximum(first, second), axis=1)
    return np.where((far >= near) & (near > .1), near, np.inf)


def cylinder_depth(directions, origin, radius, height):
    aa = np.sum(directions[:, :2] ** 2, axis=1)
    bb = 2. * directions[:, :2] @ origin[:2]
    cc = np.sum(origin[:2] ** 2) - radius**2
    disc = bb**2 - 4. * aa * cc
    result = np.full(len(aa), np.inf)
    for sign in (-1., 1.):
        t = (-bb + sign * np.sqrt(np.maximum(disc, 0.))) / np.maximum(2. * aa, 1e-20)
        h = origin[2] + t * directions[:, 2]
        valid = (disc >= 0.) & (t > .1) & (abs(h) <= height / 2)
        result = np.minimum(result, np.where(valid, t, np.inf))
    for cap in (-height / 2., height / 2.):
        t = np.divide(cap - origin[2], directions[:, 2],
                      out=np.full(len(aa), -1.), where=abs(directions[:, 2]) > 1e-12)
        p = origin[:2] + t[:, None] * directions[:, :2]
        result = np.minimum(result, np.where((t > .1) & (np.sum(p**2, axis=1) <= radius**2), t, np.inf))
    return result


def raycast(spec, origin, directions):
    distances = np.full(len(directions), np.inf)
    for part in spec["parts"]:
        local = origin.copy()
        local[2] -= part["bottom"] + part["height"] / 2 - spec["height"] / 2
        if part["kind"] == "box":
            predicted = box_depth(directions, local,
                                  np.array([part["width"], part["depth"], part["height"]]) / 2.)
        else:
            predicted = cylinder_depth(directions, local, part["radius"], part["height"])
        distances = np.minimum(distances, predicted)
    return distances


def compare(session, output):
    specs = json.loads((ROOT / "src/perception_stage2/perception_stage2/kitchen_objects.json").read_text())["objects"]
    samples = []
    seen = set()
    for path in sorted((session / "frames").glob("*.json")):
        data = json.loads(path.read_text())
        identifier = data.get("request_id")
        if identifier and identifier not in seen and data.get("success") and data["requested_class"] in specs:
            seen.add(identifier)
            samples.append((path, data))
    if not samples:
        raise RuntimeError("No successful timestamped wrist observations for calibration audit")
    with (session / "continuous_journal/poses.jsonl").open() as stream:
        independent = [json.loads(line) for line in stream]
    stamps = [row["source_sim"] for row in independent]
    deltas = []
    for path, measurement in samples:
        cls = measurement["requested_class"]
        sec, nsec = measurement["rgb_stamp"]
        stamp = sec + nsec / 1e9
        i = bisect_left(stamps, stamp)
        j = min((j for j in (i - 1, i) if 0 <= j < len(stamps)),
                key=lambda index: abs(stamps[index] - stamp))
        if abs(stamps[j] - stamp) > .025:
            continue
        poses = {row["name"]: row for row in independent[j]["poses"]}
        b_t, b_r = world_pose(poses["mobile_manipulator"])
        o_t, o_r = world_pose(poses[cls])
        with np.load(path.with_suffix(".npz"), allow_pickle=False) as frame:
            depth = frame["depth"]
            k = frame["k"]
            camera = frame["transform"]
            y, x = np.indices(depth.shape)
            y, x = y[::2, ::2].ravel(), x[::2, ::2].ravel()
            rays = np.column_stack(((x-k[2])/k[0], (y-k[5])/k[4], np.ones(len(x))))
            camera_t = b_t + b_r.apply(camera[:3, 3])
            camera_to_object = o_r.inv().as_matrix() @ b_r.as_matrix() @ camera[:3, :3]
            expected = raycast(specs[cls], o_r.inv().apply(camera_t-o_t), rays @ camera_to_object.T)
            observed = depth[y, x]
            projected = np.isfinite(expected)
            valid = projected & np.isfinite(observed) & (observed > .1)
            errors = abs(observed[valid] - expected[valid])
            plausible = errors[errors < .025]
        actual_center = b_t + b_r.apply(measurement["position"])
        deltas.append(dict(
            frame=path.stem, request_id=measurement["request_id"],
            target_class=cls, source_stamp_sim_s=stamp, independent_stamp_sim_s=stamps[j],
            center_error_m=math.dist(actual_center, o_t), projected_pixels_subsampled=int(projected.sum()),
            valid_depth_pixels_subsampled=int(valid.sum()),
            depth_within_8mm_count=int(np.count_nonzero(errors <= .008)),
            depth_within_25mm_count=len(plausible),
            median_error_m_among_25mm_inliers=float(np.median(plausible)) if len(plausible) else None,
        ))
    if not deltas:
        raise RuntimeError("No independent source-time matches for successful perception requests")
    with output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(deltas[0]))
        writer.writeheader()
        writer.writerows(deltas)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    opts = parser.parse_args()
    compare(opts.session, opts.output)
