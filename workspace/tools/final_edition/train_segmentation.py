#!/usr/bin/env python3
"""Train a kitchen YOLO11n-seg checkpoint on canonically grouped simulator data."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import time

import yaml


def validate_samples(dataset):
    groups = json.loads((dataset / "group_manifest.json").read_text())
    split_by_group = {row["group_id"]: row["split"] for row in groups["groups"]}
    with (dataset / "samples.jsonl").open() as stream:
        samples = [json.loads(line) for line in stream]
    identity, hashes = set(), {}
    by_split, labels = Counter(), Counter()
    for row in samples:
        if row["split"] != split_by_group[row["group_id"]] or row["image_path"] in identity:
            raise ValueError("Repeated sample or group split mismatch")
        identity.add(row["image_path"])
        path = dataset / row["image_path"]
        sha = hashlib.sha256(path.read_bytes()).hexdigest()
        if hashes.setdefault(sha, row["split"]) != row["split"]:
            raise ValueError("Identical pixels occur in different dataset splits")
        if not (dataset / row["label_path"]).is_file():
            raise FileNotFoundError(row["label_path"])
        by_split[row["split"]] += 1
        for name in row["label_areas_px"]:
            labels[f"{row['split']}/{name.split(':', 1)[0]}"] += 1
    for split in ("train", "validation", "test"):
        if not by_split[split] or any(not labels[f"{split}/{cls}"] for cls in groups["labels"]):
            raise ValueError(f"Missing data or kitchen class in split {split}")
    return groups["labels"], dict(by_split=by_split, by_split_class=labels,
                                   unique_rgb_hashes=len(hashes), samples=len(samples))


def train(args):
    import torch
    import ultralytics
    from ultralytics import YOLO, settings

    settings.update({key: False for key in ('sync', 'clearml', 'comet', 'dvc',
                                                  'mlflow', 'raytune', 'wandb')})

    dataset = args.dataset.resolve(strict=True)
    categories, summary = validate_samples(dataset)
    metadata = dataset / "dataset.yaml"
    definition = dict(path=str(dataset), train="images/train", val="images/val",
                      test="images/test", names={label - 1: name for name, label in categories.items()})
    if metadata.exists():
        if yaml.safe_load(metadata.read_text()) != definition:
            raise ValueError("Existing dataset configuration does not match verified input")
    else:
        with metadata.open("x") as stream:
            yaml.safe_dump(definition, stream, sort_keys=False)
    project = args.output.resolve()
    project.mkdir(parents=True)
    started = time.monotonic()
    config = dict(
        data=str(metadata), epochs=args.epochs, patience=args.patience, imgsz=640, batch=args.batch,
        project=str(project), name="training", seed=args.seed, device=args.device, lr0=args.lr, lrf=.1,
        warmup_epochs=1., warmup_bias_lr=.002, cos_lr=True,
        deterministic=True, amp=args.amp, workers=args.workers, plots=True,
        degrees=4., translate=.04, scale=.15, fliplr=.0,
        hsv_h=.012, hsv_s=.25, hsv_v=.22, mosaic=.20, close_mosaic=8,
        optimizer="AdamW",
    )
    info = dict(checkpoint_initial=str(args.weights),
                initial_sha256=hashlib.sha256(args.weights.read_bytes()).hexdigest(),
                torch=torch.__version__, ultralytics=ultralytics.__version__,
                config=config, sample_counts=summary, selection="Validation metric and early stopping")
    (project / "training_manifest.json").write_text(json.dumps(info, indent=2) + "\n")
    model = YOLO(str(args.weights.resolve(strict=True)))
    completed=dict(batches=0,optimizer_steps=0,epochs=0)
    def step_done(_optimizer,_args,_kwargs):
        completed["optimizer_steps"]+=1
    def train_started(trainer):
        trainer.optimizer.register_step_post_hook(step_done)
    def batch_done(_trainer):
        completed["batches"]+=1
    def epoch_done(trainer):
        completed["epochs"]+=1
        with (project/"optimizer_progress.jsonl").open("a") as out:
            print(json.dumps(dict(**completed,epoch=int(trainer.epoch)+1,
                                  elapsed_wall_s=time.monotonic()-started)),file=out)
    model.add_callback("on_train_start",train_started)
    model.add_callback("on_train_batch_end",batch_done)
    model.add_callback("on_train_epoch_end",epoch_done)
    model.train(**config)
    best = project / "training/weights/best.pt"
    with (project / "training_result.json").open("x") as stream:
        json.dump(dict(status="trained", checkpoint=str(best),
                      sha256=hashlib.sha256(best.read_bytes()).hexdigest(),
                      elapsed_wall_s=time.monotonic() - started, **completed), stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default="0")
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--lr", type=float, default=.0008)
    parser.add_argument("--seed", type=int, default=10752026)
    parser.add_argument("--patience", type=int, default=15)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--workers", type=int, default=0)
    parser.add_argument("--amp", action="store_true")
    train(parser.parse_args())
