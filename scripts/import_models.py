"""Stage exact authorized weights without modifying the originals."""
from pathlib import Path
from shutil import copyfile
import argparse

from integrity import ROOT, digest, read

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("round8_segmentation", type=Path)
parser.add_argument("legacy_fixture", type=Path)
args = parser.parse_args()
manifest = read(ROOT / "provenance/inputs.sha256.json")
files = {"models/round8_yolo11n_seg.pt": args.round8_segmentation,
         "models/legacy_fixture_yolo.pt": args.legacy_fixture}
for name, original in files.items():
    if not original.is_file() or digest(original) != manifest[name]:
        raise SystemExit(f"SHA-256 mismatch for {name}")
for name, original in files.items():
    destination = ROOT / name
    if destination.exists():
        if digest(destination) != manifest[name]:
            raise SystemExit(f"Existing model differs: {name}")
        continue
    copyfile(original, destination)
    if digest(destination) != manifest[name]:
        raise RuntimeError(f"Copy check failed: {name}")
print("Both original model checkpoints verified")
