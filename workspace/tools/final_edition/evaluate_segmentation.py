#!/usr/bin/env python3
"""Compare predicted visible masks and boxes with the same geometry on held-out data."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/perception_stage2"))
from perception_stage2.core import YoloDetector, color_candidates, process
from perception_stage2.segmentation_detector import SegmentationDetector


def optical_transform(camera_pose):
    result = np.eye(4)
    r_world_gazebo = Rotation.from_euler("xyz", camera_pose[3:]).as_matrix()
    result[:3, :3] = r_world_gazebo @ np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    result[:3, 3] = camera_pose[:3]
    return result


def candidate_for_box(candidate):
    x, y, width, height = candidate["bbox"]
    mask = np.zeros(candidate["mask"].shape, dtype=np.uint8)
    mask[y:y + height, x:x + width] = 1
    return dict(candidate, mask=mask)


def bounding_box_overlap(a, b):
    if b is None:
        return 0.
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    overlap = max(0, min(ax+aw,bx+bw)-max(ax,bx)) * max(0,min(ay+ah,by+bh)-max(ay,by))
    union = aw*ah + bw*bh - overlap
    return overlap / union if union > 0 else 0.


def evaluate(dataset, checkpoint, baseline_weights, output, device, split, rgb_condition="clean", compare_erosion=False):
    data = json.loads((dataset / "group_manifest.json").read_text())
    groups = {row["group_id"]: row for row in data["groups"]}
    labels = data["labels"]
    enhanced = SegmentationDetector(checkpoint, device=device, tea_erosion=1 if compare_erosion else 0)
    baseline = YoloDetector(str(baseline_weights))
    with (dataset / "samples.jsonl").open() as stream:
        samples = [sample for row in stream if (sample := json.loads(row))["split"] == split]
    if not samples:
        raise RuntimeError(f"No valid observations for split {split}")
    rows = []
    for sample in samples:
        image = cv2.imread(str(dataset / sample["image_path"]))
        if image is None:
            raise OSError(f"Missing frame {sample['image_path']}")
        if rgb_condition == "mild_blur_noise":
            # Perturb only RGB, identically for all compared routes. Preserve
            # the source-aligned depth, intrinsics, label and observation group.
            seed=int.from_bytes(hashlib.sha256(sample["image_path"].encode()).digest()[:8],"big")
            rng=np.random.default_rng(seed)
            blurred=cv2.GaussianBlur(image,(3,3),.55)
            image=np.clip(blurred+rng.normal(0.,1.3,image.shape),0.,255.).astype(np.uint8)
        with np.load(dataset / sample["raw_path"], allow_pickle=False) as raw:
            depth, class_ids, k = raw["depth_m"], raw["labels_rgb"][:, :, 2], raw["k"]
        frame_group = groups[sample["group_id"]]
        camera_name = sample["camera"]
        transform = optical_transform(frame_group["camera_poses_world"][camera_name])
        detections = enhanced.detect(image)
        valid_depth = np.isfinite(depth) & (depth > .1) & (depth < 3.)
        for cls, label in labels.items():
            truth_mask = class_ids == label
            seen = np.count_nonzero(truth_mask) >= 64
            truth_bbox = cv2.boundingRect(truth_mask.astype(np.uint8)) if seen else None
            object_pose = frame_group["poses_world"][cls]
            view_regime="upright_cylinder"
            if cls=="tea_box":
                dx,dy=transform[:2,3]-np.asarray(object_pose[:2])
                relative=math.remainder(math.atan2(dy,dx)-object_pose[5],math.pi)
                angle=abs(relative)
                if angle<=math.radians(15):
                    view_regime="mostly_narrow_face"
                elif math.pi/2-angle<=math.radians(15):
                    view_regime="mostly_wide_face"
                else:
                    view_regime="oblique_face_pair"
            model_candidates = [p for p in detections if p["class"] == cls]
            classic_detector = baseline if cls == "salt_jar" and camera_name == "initial" else color_candidates
            routes = [
                ("f3_hybrid", classic_detector),
                ("yolo11_seg_bbox", lambda image, requested: [candidate_for_box(p) for p in model_candidates]),
                ("yolo11_seg_mask", lambda image, requested: model_candidates),
            ]
            if compare_erosion:
                for pixels in (0, 2):
                    def candidate_mask(image, requested, erosion=pixels):
                        kernel = np.ones((2*erosion+1,2*erosion+1),np.uint8)
                        return [dict(p, mask=cv2.erode(p["visible_mask"].astype(np.uint8),kernel))
                                for p in model_candidates]
                    routes.append((f"yolo11_seg_mask_erode{pixels}", candidate_mask))
            for condition, detector in routes:
                actual = []
                def record_candidates(image, name):
                    found = detector(image, name)
                    actual.extend(found)
                    return found
                if condition == "f3_hybrid" and detector is color_candidates:
                    # Existing mustard cap association and classical confidence must remain active.
                    result = process(image, depth, k, transform, cls)
                    actual = color_candidates(image, cls)
                else:
                    result = process(image, depth, k, transform, cls, detector=record_candidates)
                detection_overlap=max((bounding_box_overlap(c["bbox"],truth_bbox) for c in actual),default=0.)
                if actual:
                    scores = []
                    for candidate in actual:
                        mask = candidate.get("visible_mask", candidate["mask"]) if condition == "yolo11_seg_mask" else candidate["mask"]
                        positive = mask > 0
                        overlap = np.count_nonzero(positive & truth_mask)
                        union = np.count_nonzero(positive | truth_mask)
                        scores.append(overlap / union if union else 0.)
                    iou = max(scores)
                    chosen = actual[int(np.argmax(scores))]
                    region = chosen["mask"] > 0
                    depth_used = region & valid_depth
                    depth_valid_fraction=float(depth_used.sum()/region.sum()) if region.any() else None
                    contamination = (np.count_nonzero(depth_used & ~truth_mask) / depth_used.sum()
                                     if depth_used.any() else None)
                else:
                    iou = 0.
                    contamination = None
                    depth_valid_fraction=None
                accepted = (result["success"] and result.get("candidate_count") == 1
                            and result["confidence"] >= .65)
                center_error = math.dist(result["position"], object_pose[:3]) if accepted else None
                yaw_error = None
                if accepted and result.get("orientation_valid"):
                    observed_yaw = Rotation.from_quat(result["orientation"]).as_euler("xyz")[2]
                    yaw_error = abs(math.remainder(observed_yaw - object_pose[5], math.pi))
                rows.append(dict(
                    group_id=sample["group_id"], sample_id=Path(sample["image_path"]).stem,
                    split=split, view=camera_name, class_name=cls, route=condition, rgb_condition=rgb_condition,
                    view_regime=view_regime,pickup_object_yaw_rad=object_pose[5],
                    visible_pixels=int(truth_mask.sum()), visible_target=int(seen),
                    candidate_count=len(actual), detection_match_iou50=int(detection_overlap >= .5),
                    best_detection_bbox_iou=detection_overlap, selected_region_valid_depth_fraction=depth_valid_fraction,
                    best_instance_iou=iou, selected_depth_contamination=contamination,
                    runtime_confidence_threshold=.65, geometry_accepted=int(accepted),
                    geometry_status=result["status"], center_error_m=center_error, yaw_error_rad=yaw_error,
                    false_accept=int(accepted and (not seen or detection_overlap < .5 or center_error > .025)),
                    model_inference_ms=enhanced.last_inference_ms if condition != "f3_hybrid" else None,
                    geometry_and_detector_wrapper_ms=result["latency_ms"],
                    offline_end_to_end_ms=result["latency_ms"]+(enhanced.last_inference_ms if condition!="f3_hybrid" else 0.),
                ))
    with output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--baseline-weights", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--split", choices=("validation", "test"), default="test")
    parser.add_argument("--rgb-condition", choices=("clean","mild_blur_noise"), default="clean")
    parser.add_argument("--compare-erosion", action="store_true")
    args = parser.parse_args()
    evaluate(args.dataset, args.checkpoint, args.baseline_weights, args.output, args.device, args.split,
             args.rgb_condition,args.compare_erosion)
