#!/usr/bin/env python3
"""Evaluate monitored checkpoint actions against independent source-stamped world pose."""
import argparse
import bisect
import json
import math
from pathlib import Path

from settled_fixture import evaluate_initial, observed_pose


def rows(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def matched(timestamp, estimate, poses, stamps):
    if timestamp is None or estimate is None or not stamps:
        return dict(matched=False)
    index = bisect.bisect_left(stamps,timestamp)
    choices = [j for j in (index-1,index) if 0<=j<len(stamps)]
    sample = poses[min(choices,key=lambda j:abs(stamps[j]-timestamp))]
    gap = abs(sample["source_sim"]-timestamp)
    if gap>.025:
        return dict(matched=False,gap_sim_s=gap)
    actual = observed_pose(sample["poses"],"mobile_manipulator")
    xy = math.dist(actual["xyz"][:2],estimate[:2])
    yaw = abs(math.remainder(actual["yaw_rad"]-estimate[2],math.tau))
    return dict(matched=True,estimate_map=estimate,truth=actual,error_xy_m=xy,error_yaw_rad=yaw,
                gap_sim_s=gap,reliable_transit=xy<=.20 and yaw<=.12)


def evaluate(output):
    raw = Path(json.loads((output/"session.json").read_text())["session"])
    events = rows(raw/"continuous_events.jsonl")
    poses = sorted(rows(raw/"continuous_journal/poses.jsonl"),key=lambda row:row["source_sim"])
    stamps = [row["source_sim"] for row in poses]
    decisions = []
    for path in sorted(raw.glob("localization_reliability_decision_*.json")):
        row = json.loads(path.read_text())
        match = matched(row["source_sim_s"],row.get("estimated_base_pose_map"),poses,stamps)
        decisions.append(dict(runtime=row,independent_match=match,raw_path=path.name))
    corrections = []
    for path in sorted(raw.glob("laser_correction_*.json")):
        row = json.loads(path.read_text())
        match = matched(row.get("published_scan_sim_s"),row.get("published"),poses,stamps)
        corrections.append(dict(runtime=row,independent_match=match,raw_path=path.name))
    recoveries = [json.loads(path.read_text()) for path in sorted(raw.glob("localization_reliability_recovery_*.json"))]
    case_path=output/"scene/initial_condition_case.json"
    initial=next((row for row in events if row["event"]=="initial_state"),None)
    if case_path.is_file() and initial:
        case=json.loads(case_path.read_text())
        settled=evaluate_initial(case,initial["sim"],poses)
        with (output/"settled_initial_conditions.json").open("x") as stream:
            json.dump(settled,stream,indent=2)
            stream.write("\n")
    checks = dict(completed_route=any(row["event"]=="focused_transit_probe_complete" for row in events),
                  independent_pose_at_both_corrections=len(corrections)==2 and
                  all(row["independent_match"].get("reliable_transit",False) for row in corrections),
                  no_evaluator_abort=not (raw/"evaluation_abort.json").exists())
    return dict(passed=all(checks.values()),checks=checks,decisions=decisions,corrections=corrections,
                recoveries=recoveries,sample_unit="two transit checkpoints nested in one short physical rollout",
                raw_session=str(raw))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    result=evaluate(args.output)
    with (args.output/"transit_probe_evaluation.json").open("x") as stream:
        json.dump(result,stream,indent=2)
        stream.write("\n")
    print(json.dumps(result,indent=2))
