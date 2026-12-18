#!/usr/bin/env python3
"""Reconcile every development launch with its strict evaluator and event evidence."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else None


def summarize(task):
    ledger = task / "experiments/development/attempts.tsv"
    starts, finishes = {}, {}
    with ledger.open(newline="") as stream:
        for attempt, record, stamp, detail in csv.reader(stream, delimiter="\t"):
            if record == "started":
                if attempt in starts:
                    raise ValueError(f"Duplicated development launch {attempt}")
                starts[attempt] = stamp, detail
            elif record == "ended":
                if attempt in finishes:
                    raise ValueError(f"Duplicated development terminal event {attempt}")
                finishes[attempt] = stamp, detail
    if not finishes.keys() <= starts.keys():
        raise ValueError("Terminal outcomes without an attempt")
    rows = []
    for attempt, (start, purpose) in starts.items():
        output = task / "workspace/log" / attempt
        runner = read_json(output / "run.json")
        physical = read_json(output / "physical_acceptance_final_v1.json")
        provenance = read_json(output / "runtime_manifest.json") or {}
        session = read_json(output / "session.json")
        observer, action_results, sequence = None, [], None
        event_phase, event_step = None, None
        if session:
            raw = Path(session["session"])
            observer = read_json(raw / "continuous_observer_result.json")
            events_path = raw / "continuous_events.jsonl"
            if events_path.is_file():
                with events_path.open() as records:
                    for line in records:
                        try:
                            event = json.loads(line)
                        except json.JSONDecodeError:
                            break
                        if event["event"] == "bt_feedback":
                            event_phase, event_step = event["phase"], event["step"]
                        if event["event"] == "action_result":
                            action_results.append(event)
                        if event["event"] in ("sequence_complete", "sequence_failed"):
                            sequence = event
        end, detail = finishes.get(attempt, ("", "running"))
        terminal_state = observer.get("status") if observer else None
        if not end:
            outcome = "running"
        elif physical and physical["full_continuous_strict_success"]:
            outcome = "passed"
        elif terminal_state == "EVALUATION_ABORT":
            outcome = "evaluator_stop"
        elif terminal_state == "FAILED":
            outcome = "task_failed"
        elif terminal_state == "READINESS_COMPLETE":
            outcome = "readiness_complete"
        elif terminal_state == "COMPLETE":
            outcome = "strict_verification_failed"
        elif terminal_state is None or terminal_state == "INCOMPLETE":
            outcome = "incomplete_with_evidence" if session else "failed_before_simulation"
        else:
            outcome = "terminal_unclassified"
        rows.append(dict(
            attempt_id=attempt, phase="development", run_mode=purpose, started_utc=start,
            ended_utc=end, outcome=outcome, observer_status=terminal_state or "",
            wall_duration_s=(datetime.fromisoformat(end) - datetime.fromisoformat(start)).total_seconds()
            if end else None, sim_duration_s=physical.get("final_sim") if physical else None,
            guaranteed_no_reset=physical.get("checks", {}).get("one_Gazebo_server_start_in_run")
            if physical else None, physical_success=physical.get("full_continuous_strict_success")
            if physical else None, reported_delivery_actions_passed=sum(e.get("success", False) for e in action_results),
            physical_deliveries_passed=sum(r["passed"] for r in physical.get("per_object", {}).values())
            if physical else None, last_phase=event_phase, last_bt_step=event_step,
            terminal_reason=(observer or {}).get("reason") or (sequence or {}).get("reason"),
            source_head=provenance.get("source_head"), source_diff_sha256=provenance.get("source_diff_sha256"),
            weights_sha256=provenance.get("weights_sha256"),
            evaluator_sha256=physical.get("verifier_sha256") if physical else None,
            runner_wall_s=runner.get("wall_seconds") if runner else None,
            evidence_path=str(output.relative_to(task)),
            observer_evidence_path=session["session"] if session else "", terminal_runner_detail=detail,
        ))
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = summarize(args.task.resolve())
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
