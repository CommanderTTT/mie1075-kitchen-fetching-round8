#!/usr/bin/env python3
"""Import historical sensor and truth journals before deriving replay labels."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import random
import shutil
import xml.etree.ElementTree as ET


def geometry(attempt):
    scene = attempt / "scene"
    manifest = json.loads((scene / "manifest.json").read_text())
    world = ET.parse(scene / "world.sdf")
    objects = {}
    for name in ("salt_jar", "mustard_bottle", "tea_box"):
        model = world.find(f"world/model[@name='{name}']")
        if model is not None:
            objects[name] = list(map(float, model.findtext("pose").split()))
    return dict(robot_spawn=manifest["robot_spawn"], objects=objects)


def import_inputs(sources, output, seed, repetitions):
    grouped = defaultdict(list)
    for source in sources:
        for attempt in sorted(source.iterdir()):
            journal = attempt / "session/continuous_journal"
            if not all((journal / f"{file}.jsonl").is_file() and
                       (journal / f"{file}.jsonl").stat().st_size
                       for file in ("laser_scans", "poses")):
                continue
            if not (attempt / "scene/manifest.json").is_file():
                continue
            details = geometry(attempt)
            # Normalize through numeric JSON rather than source file formatting.
            signature = dict(robot_spawn=[float(value) for value in details["robot_spawn"]],
                             objects=details["objects"])
            key = hashlib.sha256(json.dumps(signature, sort_keys=True).encode()).hexdigest()[:16]
            grouped[key].append((attempt, signature))
    order = sorted(grouped)
    random.Random(seed).shuffle(order)
    if len(order) < 6:
        raise RuntimeError("Need at least six different initial geometric configurations")
    hold = max(2, len(order) // 5)
    output.mkdir(parents=True)
    manifest = []
    for index, key in enumerate(order):
        split = "test" if index < hold else "validation" if index < 2 * hold else "train"
        candidates = sorted(grouped[key], key=lambda item: item[0].name)
        for attempt, start in candidates[:repetitions]:
            dest = output / attempt.name
            dest.mkdir()
            hashes = {}
            journal = attempt / "session/continuous_journal"
            for file in ("laser_scans.jsonl", "poses.jsonl", "mission_events.jsonl"):
                src = journal / file
                if src.is_file():
                    copied = dest / file
                    shutil.copy2(src, copied)
                    with copied.open("rb") as stream:
                        hashes[file] = hashlib.file_digest(stream, "sha256").hexdigest()
            manifest.append(dict(group_id=f"historical_{key}", split=split, attempt=attempt.name,
                                 source=str(attempt), poses=start, sha256=hashes))
    (output / "group_manifest.json").write_text(json.dumps(dict(
        schema="historical-localization-inputs-v1", seed=seed,
        selection="sorted attempt identity within geometry before label derivation",
        groups=len(order), attempts=manifest,
    ), indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, action="append", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=1075)
    parser.add_argument("--repetitions", type=int, default=2)
    args = parser.parse_args()
    import_inputs(args.source, args.output, args.seed, args.repetitions)
