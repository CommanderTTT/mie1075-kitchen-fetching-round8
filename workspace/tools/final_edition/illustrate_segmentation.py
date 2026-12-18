#!/usr/bin/env python3
"""Recompute two traceable held-out mask and depth examples."""
import argparse
import csv
import json
import os
from pathlib import Path
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"src/perception_stage2"))
from perception_stage2.segmentation_detector import SegmentationDetector


def draw(dataset,checkpoint,measurements,output):
    with measurements.open() as stream:
        rows=list(csv.DictReader(stream))
    by_route={(r["sample_id"],r["class_name"],r["route"]):r for r in rows}
    examples=[]
    for row in rows:
        cls=row["class_name"]
        sample=row["sample_id"]
        if row["route"]!="yolo11_seg_mask" or row["visible_target"]!="1" or float(row["best_instance_iou"])<.8:
            continue
        if cls=="mustard_bottle" and row["geometry_accepted"]=="1" and (
            by_route[sample,cls,"yolo11_seg_bbox"]["geometry_accepted"]=="0"
        ) and not any(r["class_name"]==cls for r in examples):
            examples.append(row)
        if cls=="tea_box" and ("GEOMETRY" in row["geometry_status"]) and not any(
            r["class_name"]==cls for r in examples
        ):
            examples.append(row)
    examples.sort(key=lambda row:row["class_name"])
    if len(examples)!=2:
        raise ValueError("The specified contrasting test examples are unavailable")
    detector=SegmentationDetector(checkpoint)
    samples={Path(row["image_path"]).stem:row for row in
             (json.loads(line) for line in (dataset/"samples.jsonl").read_text().splitlines())}
    labels=json.loads((dataset/"group_manifest.json").read_text())["labels"]
    fig,axes=plt.subplots(len(examples),3,figsize=(9.5,5.3))
    trace=[]
    for index,row in enumerate(examples):
        sample=samples[row["sample_id"]]
        image=cv2.imread(str(dataset/sample["image_path"]))
        predicted=detector(image,row["class_name"])
        with np.load(dataset/sample["raw_path"],allow_pickle=False) as payload:
            truth=payload["labels_rgb"][:,:,2]==labels[row["class_name"]]
            depth=payload["depth_m"]
        def iou(pred):
            mask=pred["visible_mask"]
            return np.count_nonzero(mask & truth)/np.count_nonzero(mask | truth)
        chosen=max(predicted,key=iou)
        overlay=image[:,:,::-1].copy()
        mask=chosen["visible_mask"]
        overlay[mask]=.60*overlay[mask]+.40*np.array([25,225,195])
        contour=cv2.findContours(truth.astype(np.uint8),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
        cv2.drawContours(overlay,contour,-1,(255,215,59),1)
        actual=axes[index].tolist()
        actual[0].imshow(image[:,:,::-1])
        actual[1].imshow(overlay)
        valid=(chosen["mask"]>0)&np.isfinite(depth)&(depth>.1)&(depth<3)
        draw_depth=np.ma.masked_where(~valid,depth)
        actual[2].imshow(draw_depth,cmap="viridis",interpolation="nearest")
        actual[0].set_ylabel(row["class_name"].replace("_"," ").title())
        actual[1].set_xlabel(f"Mask IoU {iou(chosen):.3f}")
        decision="Geometry accepted" if row["geometry_accepted"]=="1" else "Geometry rejected"
        actual[2].set_xlabel(decision)
        for axis in actual:
            axis.set_xticks([])
            axis.set_yticks([])
        trace.append(dict(group_id=sample["group_id"],sample_id=row["sample_id"],
                          image_path=sample["image_path"],raw_path=sample["raw_path"],
                          target=row["class_name"],measured=by_route[row["sample_id"],row["class_name"],row["route"]],
                          matched_box=by_route[row["sample_id"],row["class_name"],"yolo11_seg_bbox"]))
    for axis,title in zip(axes[0],("Captured RGB","Predicted mask and label outline","Depth sent to geometry")):
        axis.set_title(title)
    fig.tight_layout()
    output.mkdir(parents=True,exist_ok=True)
    for suffix in ("png","pdf"):
        fig.savefig(output/f"mask_depth_examples.{suffix}",dpi=300,bbox_inches="tight")
    plt.close(fig)
    (output/"mask_depth_example_sources.json").write_text(json.dumps(trace,indent=2)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset",type=Path)
    parser.add_argument("checkpoint",type=Path)
    parser.add_argument("measurements",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    draw(args.dataset,args.checkpoint,args.measurements,args.output)
