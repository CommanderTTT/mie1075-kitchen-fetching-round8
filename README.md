# MIE1075 Kitchen Fetching | Round 8

This ROS 2 / Gazebo project simulates one continuous mission: deliver salt to the left stovetop location, mustard to the right one, then tea into the red container. Use it only in simulation. The original acceptance rules and 1,800-second task watchdog are preserved.

## Recorded results

Run the standard-library verifier offline before installing ROS.

```bash
python3 -I -B team_results/verify.py
```

The recorded formal cohort had **17/18 strict new-layout passes** and **6/6 predetermined repeat passes**. All six repeat pairs matched and passed on both launches. OBJ01 failed at connected salt lift planning. This command recomputes recorded results. The physical reproduction below is an independent run on the exposed R7F01 development fixture.

## Prerequisites

Use Ubuntu 24.04 on WSL2 with working WSLg and an NVIDIA adapter supporting CUDA 12.8. Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), Gazebo Harmonic, and initialize and update rosdep. Core packages include Gazebo `gz-sim8`, MoveIt 2, Nav2, and ROS 2 control. The upstream package inventory and original Python environment snapshots are in `runtime/system_ros_packages.tsv` and `env/`. The reproduction installs CUDA PyTorch 2.11.0, TorchVision 0.26.0 and Ultralytics 8.4.184 into a fresh checkout-local environment.

Keep this checkout and its build on a writable drive with at least 20 GiB free. This wrapper uses WSLg's X11 socket and per-run Gazebo transport and ROS identifiers restricted to local discovery. It requires working unprivileged user/mount namespaces. Leave other ROS/Gazebo jobs idle. The launcher locks across participating clones and the original read-only idle guard refuses to run alongside an existing simulator.

## Build and run R7F01

After receiving access, clone the private repository into a new directory. Before building, obtain the two exact authorized checkpoints from the project owner via an approved handoff. Their SHA-256 digests are in `provenance/inputs.sha256.json` under `models/round8_yolo11n_seg.pt` and `models/legacy_fixture_yolo.pt`. The second file is needed by the original fixture preparation chain. The Round 8 segmentation weights drive live perception. The two JSON rankers are included. There is no training or automatic replacement of the supplied models.

```bash
# From the root of your new clone. Skip setup_system.sh if dependencies already exist.
bash scripts/setup_system.sh
bash scripts/setup_python.sh
python3 -I -B team_results/verify.py
python3 -B scripts/import_models.py "$ROUND8_YOLO_PATH" "$LEGACY_FIXTURE_YOLO_PATH"
python3 -B scripts/integrity.py
bash scripts/build.sh
bash scripts/reproduce.sh R7F01
```

Set `ROUND8_YOLO_PATH` and `LEGACY_FIXTURE_YOLO_PATH` to the authorized exact checkpoint files on your machine. The reproducible source and the evaluator resolve within this new checkout. A successful command prints `Independent strict mission pass: True`. Keep the fresh `workspace/log/r8_repro_*/physical_acceptance_final_v1.json` and `runtime_integrity_after.json`. Console output and the immutable per-run launch configuration are written under `workspace/log/portable/`. Those folders retain failures too.

## Provenance and licensing

`provenance/original_release.json` records the exact Round 8 source revision, lock digest, model digests, and original evaluator digest. Portability changes remove historical worktree and credential dependencies, specify checkout-local setup, and create build and launch receipts from the actual new checkout. A rebuild has its own installation hashes and independent experimental result. The original evaluator file is byte-identical. The release excludes historical logs, environments, video and training datasets.

The two PyTorch checkpoints contain historical machine-path metadata and are supplied separately only where the owner can authorize sharing under the [Ultralytics license terms](https://www.ultralytics.com/license). Keep the original model bytes and license notices. The UR description and MiR description packages retain their upstream license files. ROS, Gazebo, PyTorch, and Ultralytics are installed from upstream packages.
