"""Verify distributed project bytes and pin the installation produced by this clone."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent
WORKSPACE = ROOT / "workspace"
INPUTS = ROOT / "provenance/inputs.sha256.json"
RECEIPT = ROOT / ".receipts/build.json"
INSTALL = WORKSPACE / "install/round8"
PLUGINS = ("libstage4_timing_probe.so", "libmie1075_native_clock.so", "libmie1075_native_physical_evidence.so")


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_text())


def write(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")


def head():
    return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()


def verify_inputs():
    for name, expected in read(INPUTS).items():
        path = ROOT / name
        if not path.is_file() or path.is_symlink() or digest(path) != expected:
            raise ValueError(f"Distributed input failed SHA-256 verification: {name}")
    original = read(ROOT / "provenance/original_release.json")
    if digest(WORKSPACE / "tools/continuous_final/evaluate.py") != original["evaluator_sha256"]:
        raise ValueError("Original physical evaluator does not match")
    options = read(ROOT / "configs/options.json")
    for name, expected in original["model_hashes"].items():
        if digest(ROOT / options[name]) != expected:
            raise ValueError(f"Frozen model does not match: {name}")


def installation():
    overlay = [p for p in INSTALL.rglob("*") if p.is_file() and "__pycache__" not in p.parts]
    plugins = [WORKSPACE / "build/stage4_timing" / p for p in PLUGINS]
    if not (INSTALL / "local_setup.bash").is_file():
        raise ValueError("Run bash scripts/build.sh in this clone first")
    return {str(p.relative_to(WORKSPACE)): digest(p) for p in sorted(overlay + plugins)}


def verify_build():
    stored = read(RECEIPT)
    if head() != stored["commit"] or digest(INPUTS) != stored["input_manifest_sha256"]:
        raise ValueError("The installation was built for a different project revision")
    if installation() != stored["artifacts"]:
        raise ValueError("Locally built ROS files or Gazebo plug-ins changed")
    return stored


if __name__ == "__main__":
    verify_inputs()
    operation = sys.argv[1] if len(sys.argv) > 1 else "inputs"
    if operation == "build":
        RECEIPT.parent.mkdir(exist_ok=True)
        write(RECEIPT, dict(commit=head(), input_manifest_sha256=digest(INPUTS), artifacts=installation()))
    elif operation == "installation":
        verify_build()
    elif operation != "inputs":
        raise SystemExit("Choose inputs, build or installation")
    print(f"Round 8 {operation} verification passed")
