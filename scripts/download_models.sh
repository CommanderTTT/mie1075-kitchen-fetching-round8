#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
repo=CommanderTTT/mie1075-kitchen-fetching-round8
tag=round8-yolo-weights-v1
command -v gh >/dev/null || { echo 'Install GitHub CLI and authenticate with gh auth login.' >&2; exit 2; }
[[ "$(gh repo view "$repo" --json visibility --jq .visibility)" == PRIVATE ]] ||
    { echo 'Expected an accessible private repository.' >&2; exit 2; }

mkdir -p temp
download_dir=$(mktemp -d "$PWD/temp/models.XXXXXXXX")
trap 'rm -f -- "$download_dir/round8_yolo11n_seg.pt" "$download_dir/legacy_fixture_yolo.pt"; rmdir -- "$download_dir"' EXIT
gh release download "$tag" --repo "$repo" --dir "$download_dir" \
    --pattern round8_yolo11n_seg.pt --pattern legacy_fixture_yolo.pt
python3 -B scripts/import_models.py \
    "$download_dir/round8_yolo11n_seg.pt" "$download_dir/legacy_fixture_yolo.pt"
