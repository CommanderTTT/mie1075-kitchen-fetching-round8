#!/usr/bin/env python3
"""Offline regression of optional timestamp ordering; includes stale/NaN fail-closed checks."""
import argparse,json,threading,math
from pathlib import Path
from collections import deque
from types import SimpleNamespace as S
from sensor_msgs.msg import JointState
from perception_stage2.docking import Docking
p=argparse.ArgumentParser();p.add_argument('--bus',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
def node(reject):return S(lock=threading.Lock(),joints={},state_trace_enabled=False,reject_regressive_joint_states=reject,get_clock=lambda:S(now=lambda:S(nanoseconds=1000000000)),get_parameter=lambda k:S(value=0. if k=='transport_wrist3' else [0.,-1.5708,1.5708,0.,0.,0.]))
def send(n,stamp,nn,v):
 m=JointState();m.header.stamp.sec=int(stamp);m.header.stamp.nanosec=round((stamp-int(stamp))*1e9);m.name=nn;m.position=v;Docking.joint_state(n,m,{})
base=node(False);fixed=node(True);regressions=0;kept=0
for line in a.bus.read_text().splitlines():
 r=json.loads(line);prev={k:v[1] for k,v in fixed.joints.items()};send(base,r['stamp_sim'],r['names'],r['positions']);send(fixed,r['stamp_sim'],r['names'],r['positions'])
 for k,st in prev.items():assert fixed.joints[k][1]>=st
 for k in r['names']:
  if k in prev and r['stamp_sim']<prev[k]:regressions+=1;kept+=fixed.joints[k][1]==prev[k]
# Full instrumented callback timing replay, values synthetic: validates ordering only.
probe=json.loads(next(a.bus.parent.glob('freshness_probe_*.json')).read_text());timing=node(True);timing_regressions=0
for row in probe['trace']:
 if row['kind']!='callback':continue
 old={k:v[1] for k,v in timing.joints.items()};send(timing,row['stamp_sim'],row['names'],[0.]*len(row['names']))
 timing_regressions+=any(k in old and row['stamp_sim']<old[k] for k in row['names'])
 assert all(timing.joints[k][1]>=st for k,st in old.items())
isolated=0
for row in probe['trace']:
 if row['kind']!='callback' or not row['regressions']:continue
 q=node(True)
 for k,delta in row['regressions'].items():q.joints[k]=(0.,row['stamp_sim']+delta)
 before=q.joints.copy();send(q,row['stamp_sim'],row['names'],[0.]*len(row['names']))
 assert all(q.joints[k]==v for k,v in before.items());isolated+=1
# Explicit adversarial ordering, wheel-only messages, stale and NaN states.
n=node(True);pose=[0.,-1.5708,1.5708,0.,0.,0.]
send(n,.99,names,pose);send(n,.1,names,[2.]*6);assert all(math.isclose(st,.99) for _,st in n.joints.values());send(n,1.,['left_wheel_joint'],[0.]);Docking.hold_and_stow(n,False)
send(n,1.01,names,pose);assert all(math.isclose(n.joints[k][1],1.01) for k in names)
fail_closed=[]
for kind,st,values in [('stale',.499,pose),('nonfinite',.99,[float('nan')]*6)]:
 q=node(True);send(q,st,names,values)
 try:Docking.hold_and_stow(q,False)
 except ValueError as e:assert str(e)=='arm state not fresh';fail_closed.append(kind)
 else:raise AssertionError('Safety check bypassed')
r={'passed':True,'isolated_recorded_regression_events_verified':isolated,'sampled_trace_regressive_callbacks_replayed':timing_regressions,'timing_replay_values':'synthetic zero; timestamp policy only','sampled_joint_regressions':regressions,'newest_measurements_preserved':kept,'adversarial_ordering_passed':True,'partial_wheel_message_preserved_arm':True,'newer_measurement_accepted':True,'fail_closed_cases':fail_closed,'freshness_threshold_seconds':.5,'simulation_runs':0,'physical_validation':False}
a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
