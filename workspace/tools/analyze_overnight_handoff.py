#!/usr/bin/env python3
"""Saved ROS odometry and service timing; diagnostic, no runtime control."""
import json,math,bisect
from pathlib import Path
import numpy as np
from stage3_evidence_time import source_sim
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/overnight_reliability_speed';rows=[]
for t in json.load(open(D/'trials.json')):
 if t['status']!='finished' or not t.get('session'):continue
 s=Path(t['session'])
 if not (s/'odom.json').exists():continue
 odom=json.load(open(s/'odom.json'));ts=[x['wall'] for x in odom]
 if not ts:continue
 for f in s.glob('precision_pickup_*json'):
  j=json.load(open(f));end=int(f.stem.split('_')[-1])/1e9;start=end-j['wall_seconds'];samples=[x for x in odom if start<=x['wall']<=min(start+2,end)];first=odom[max(0,bisect.bisect_left(ts,start)-1)];last=min(odom,key=lambda x:abs(x['wall']-(start+2)));pos=lambda r:np.array([r['msg']['pose']['pose']['position'][k] for k in ['x','y']]);twist=lambda r:r['msg']['twist']['twist'];v=twist(first);row={'trial':t['id'],'success':j['success'],'message':j['message'],'service_start_monotonic':start,'service_wall_seconds':j['wall_seconds'],'last_prior_odom_age_wall_s':start-first['wall'],'initial_odom_speed_m_s':math.hypot(v['linear']['x'],v['linear']['y']),'initial_odom_yaw_rate_rad_s':v['angular']['z'],'odom_translation_first2wallseconds_mm':float(np.linalg.norm(pos(last)-pos(first))*1000),'first_tf_waits':[x for x in j.get('state_trace',[]) if x['kind']=='tf_wait'][:3],'evaluation_only':True}
  waits=[x for x in j.get('state_trace',[]) if x['kind']=='tf_wait' and start-.01<=x['wall']<=end]
  if waits:
   t0=waits[0]['stamp_sim'];t1=waits[-1]['stamp_sim'];source=[]
   for x in odom:
    m=x['msg'];st=m['header']['stamp'];q=m['pose']['pose']['orientation'];source.append([st['sec']+st['nanosec']*1e-9,m['pose']['pose']['position']['x'],m['pose']['pose']['position']['y'],math.atan2(2*(q['w']*q.get('z',0)+q.get('x',0)*q.get('y',0)),1-2*(q.get('y',0)**2+q.get('z',0)**2))])
   v=np.array(source);v[:,3]=np.unwrap(v[:,3]);delta=np.array([np.interp(t1,v[:,0],v[:,k])-np.interp(t0,v[:,0],v[:,k]) for k in range(1,4)]);row['scan_source_interval']=[t0,t1];row['odom_source_aligned_delta']={'xy_mm':float(np.linalg.norm(delta[:2])*1000),'yaw_deg':float(np.degrees(delta[2]))}
   truth=[]
   for packet in json.load(open(s/'poses_ground_truth.json')):
    tm=source_sim(packet);obj=next((z for z in packet['data'] if z['name']=='mobile_manipulator'),None)
    if tm is None or not obj:continue
    q=obj['orientation'];truth.append([tm,obj['position']['x'],obj['position']['y'],math.atan2(2*(q['w']*q.get('z',0)+q.get('x',0)*q.get('y',0)),1-2*(q.get('y',0)**2+q.get('z',0)**2))])
   v=np.array(truth);v=v[np.argsort(v[:,0])];v[:,3]=np.unwrap(v[:,3]);delta=np.array([np.interp(t1,v[:,0],v[:,k])-np.interp(t0,v[:,0],v[:,k]) for k in range(1,4)]);row['truth_source_aligned_delta']={'xy_mm':float(np.linalg.norm(delta[:2])*1000),'yaw_deg':float(np.degrees(delta[2]))};row['warning']='Source-aligned deltas, not earlier reception-time motion. Ground truth evaluation only.'
  rows.append(row)
(D/'handoff_diagnosis.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps([r for r in rows if r['trial'].startswith('T08')],indent=2))
