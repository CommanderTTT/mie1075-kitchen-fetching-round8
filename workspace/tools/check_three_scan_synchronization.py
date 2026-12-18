#!/usr/bin/env python3
"""Replay actual failed timing; no ROS node, no commands, unchanged age bounds."""
import json,sys,types
from pathlib import Path
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.scan_synchronization import select_synchronized_scan,stamp_seconds
s=R/'log/grasp_stage3/runtime/session_20261028_050229_699599';now=127.977;latest_tf=127.82;last_accepted=126.655;packets=json.load(open(s/'laser_scans.json'));scans=[]
for x in packets:
 h=x['msg']['header']['stamp'];t=h['sec']+h['nanosec']*1e-9
 if t<=now:scans.append(types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(**h))))
ready=lambda m:stamp_seconds(m)<=latest_tf;chosen=select_synchronized_scan(scans,now,last_accepted,ready);assert chosen and abs(stamp_seconds(chosen)-127.81)<1e-6
assert select_synchronized_scan(scans,now,stamp_seconds(chosen),ready) is None
assert select_synchronized_scan(scans,now+1,last_accepted,ready) is None
assert select_synchronized_scan(scans,now,last_accepted,lambda scan:False) is None
r={'passed':True,'source_session':str(s),'clock_sim':now,'latest_processed_tf_sim':latest_tf,'last_successfully_consumed_scan_sim':last_accepted,'selected_scan_sim':stamp_seconds(chosen),'selected_age_sim':now-stamp_seconds(chosen),'unchanged_freshness_bounds':[-.02,.5],'negative_checks':['consumed observation rejected','stale observations rejected','missing exact TF rejected'],'no_execution':True};p=R/'docs/verification/three_object_completion_20261028/scan_tf_pairing_offline.json';p.write_text(json.dumps(r,indent=2)+'\n');print(r)
