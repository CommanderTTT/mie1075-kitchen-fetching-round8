"""Run one isolated, simulator-only, strict three-object Round 8 reproduction."""
import os
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

from ament_index_python.packages import get_package_prefix

from integrity import INSTALL, INPUTS, ROOT, WORKSPACE, digest, head, read, verify_build, verify_inputs, write

PACKAGES = ("perception_stage2", "pick_place_orchestrator", "base_placement_optimizer",
            "mobile_manipulator_gazebo", "mobile_manipulator_moveit_config", "mobile_manipulator_nav",
            "mobile_manipulator_description", "mir_description", "ur_description")
SECONDS = 1800
VARIANT = "ROUND8_PORTABLE"
MODEL_OPTIONS = ("MIE1075_SEGMENTATION_MODEL", "MIE1075_GRASP_RANKER", "MIE1075_R7_LIFT_FAMILY_RANKER")


def main(case_name):
    if case_name != "R7F01":
        raise SystemExit("Only the exposed R7F01 development fixture is shipped")
    verify_inputs()
    receipt = verify_build()
    fixture = ROOT / "configs" / f"{case_name}.json"
    options = read(ROOT / "configs/options.json")
    for name in MODEL_OPTIONS:
        options[name] = str(ROOT / options[name])
    env = {k: v for k, v in os.environ.items() if not k.startswith(("MIE1075_", "GRASP_"))}
    env.update(options, MIE1075_LEARNING_PYTHON=str(ROOT/"runtime/learning_python/bin/python"),
               MIE1075_MISSION_TOOLS=str(WORKSPACE/"tools"), MIE1075_EVIDENCE_ROOT=str(WORKSPACE/"log"),
               MIE1075_RUN_VARIANT=VARIANT, GRASP_LAUNCH_PACKAGE="perception_stage2")
    for name in MODEL_OPTIONS:
        env[name + "_SHA256"] = digest(Path(options[name]))
    prefixes = {p: get_package_prefix(p) for p in PACKAGES}
    if any(Path(prefixes[p]) != INSTALL/p for p in PACKAGES):
        raise ValueError("ROS did not resolve every package from the current clone")
    attempt = f"r8_repro_{datetime.now(timezone.utc):%Y%m%d_%H%M%S}_{uuid4().hex[:8]}"
    sessions = WORKSPACE / "log"
    evidence = sessions / "portable" / attempt
    evidence.mkdir(parents=True)
    output = sessions / attempt
    window = evidence / "window.json"
    lock = evidence / "candidate.json"
    artifact_hashes = dict(receipt["artifacts"])
    artifact_hashes.update({os.path.relpath(ROOT/k, WORKSPACE): v for k, v in read(INPUTS).items()})
    write(lock, dict(scope="portable_reproduction_only", protocol_version=2, variant=VARIANT, control_source=head(),
                     source_diff_sha256=digest_of_source_diff(), artifact_sha256=artifact_hashes,
                     package_prefixes=prefixes, case_hashes=[digest(fixture)], seconds=SECONDS, no_record=True,
                     targets_sha256=digest(WORKSPACE/"config/continuous_delivery_targets.yaml"),
                     learned_environment=options))
    write(window, dict(status="active", last_trial_finish_epoch=time.time()+SECONDS+240))
    env["CONTINUOUS_SESSION_FILE"] = str(window)
    env["GRASP_OBSERVER_PYTHON"] = str(ROOT/"runtime/baseline_python/bin/python")
    command = [sys.executable, str(WORKSPACE/"tools/continuous/run.py"), "--output", str(output),
               "--no-record", "--seconds", str(SECONDS), "--variant", VARIANT,
               "--case", str(fixture), "--frozen", str(lock)]
    print(f"Attempt: {attempt}\nEvidence: {output}\nDriver log: {evidence/'console.log'}", flush=True)
    with (evidence / "console.log").open("x") as log:
        runner = subprocess.run(command, env=env, cwd=WORKSPACE, stdout=log, stderr=subprocess.STDOUT)
        evaluation = None
        if (output/"session.json").is_file() and (output/"run.json").is_file():
            evaluation = subprocess.run([sys.executable, str(WORKSPACE/"tools/continuous_final/evaluate.py"),
                                         "--output", str(output)], cwd=WORKSPACE, env=env, stdout=log,
                                        stderr=subprocess.STDOUT).returncode
    verdict = output / "physical_acceptance_final_v1.json"
    strict = verdict.is_file() and read(verdict).get("full_continuous_strict_success") is True
    verify_inputs()
    verify_build()
    passed = runner.returncode == evaluation == 0 and strict
    write(evidence / "result.json", dict(strict_pass=passed, runner=runner.returncode, evaluator=evaluation,
                                        verdict=str(verdict.relative_to(ROOT))))
    print(f"Independent strict mission pass: {passed}")
    return 0 if passed else 2


def digest_of_source_diff():
    import hashlib
    diff = subprocess.check_output(["git", "diff", "HEAD", "--", "src", "tools", "config"], cwd=WORKSPACE)
    if diff:
        raise ValueError("Workspace has unexpected tracked edits")
    return hashlib.sha256(diff).hexdigest()


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
