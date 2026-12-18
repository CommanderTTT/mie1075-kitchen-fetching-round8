#!/usr/bin/env python3
"""Paired physical observation evidence; source-time truth is evaluation only."""
import json,collections,math
from pathlib import Path
import numpy as np,cv2
from scipy.spatial.transform import Rotation,Slerp
from stage3_evidence_time import source_sim
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/overnight_reliability_speed';t=next(x for x in json.load(open(D/'trials.json')) if x['id']=='T12_v2_openview_observation');s=Path(t['session']);g=json.load(open(s/'gripper_states.json'));stamp=lambda h:h['sec']+h['nanosec']*1e-9;gt=np.array([stamp(x['msg']['header']['stamp']) for x in g]);gp=np.array([x['msg']['feedback']['positions'] for x in g]);truth={}
for p in json.load(open(s/'poses_ground_truth.json')):
 e={x['name']:x for x in p['data']};tm=source_sim(p)
 if tm is not None and {'mobile_manipulator','workpiece'}<=e.keys():truth[tm]=e
ts=np.array(sorted(truth));bs=Rotation.from_quat([[truth[v]['mobile_manipulator']['orientation'].get(k,1 if k=='w' else 0) for k in ['x','y','z','w']] for v in ts]);rot=Slerp(ts,bs);bp=np.array([[truth[v]['mobile_manipulator']['position'][k] for k in 'xyz'] for v in ts]);op=np.array([[truth[v]['workpiece']['position'][k] for k in 'xyz'] for v in ts]);rows=[];pictures={}
for p in sorted((s/'frames').glob('*.json')):
 m=json.load(open(p));tm=stamp(m['observation_stamp']);q=np.array([np.interp(tm,gt,gp[:,k]) for k in range(2)]);state='closed' if max(q)<.002 else 'open' if min(q)>.038 else 'transition';row={'frame':p.stem,'sim':tm,'state':state,'warmup_excluded':tm<5,'success':m['success'],'status':m['status'],'finger_positions_m':q.tolist(),'latency_ms':m.get('latency_ms')}
 if m['success'] and ts[0]<=tm<=ts[-1]:
  expected=rot(tm).inv().apply(np.array([np.interp(tm,ts,op[:,k])-np.interp(tm,ts,bp[:,k]) for k in range(3)]));row['position_error_mm']=float(np.linalg.norm(expected-np.array(m['position']))*1000)
 if tm>=5 and state in ['closed','open']:
  im=np.load(p.with_suffix('.npz'))['rgb'];b=cv2.inRange(cv2.cvtColor(im,cv2.COLOR_BGR2HSV),np.array([15,80,50]),np.array([40,255,255]));b=cv2.morphologyEx(b,cv2.MORPH_OPEN,np.ones((3,3),np.uint8));cs,_=cv2.findContours(b,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
  if cs:
   c=max(cs,key=cv2.contourArea);a=cv2.contourArea(c);h=cv2.contourArea(cv2.convexHull(c));row['largest_contour_solidity']=a/h if h else None
  if state not in pictures:pictures[state]={'frame':p.stem,'image':im}
 rows.append(row)
summary={}
for state in ['closed','open','transition']:
 a=[x for x in rows if x['state']==state and not x['warmup_excluded']];v=[x['position_error_mm'] for x in a if x.get('success') and 'position_error_mm' in x];summary[state]={'n':len(a),'valid':sum(x['success'] for x in a),'status':dict(collections.Counter(x['status'] for x in a)),'mean_error_mm_valid_subset':float(np.mean(v)) if v else None,'max_error_mm_valid_subset':max(v) if v else None,'mean_processing_ms':float(np.mean([x['latency_ms'] for x in a])) if a else None,'mean_contour_solidity':float(np.mean([x['largest_contour_solidity'] for x in a if x.get('largest_contour_solidity') is not None])) if any(x.get('largest_contour_solidity') is not None for x in a) else None}
for state,x in pictures.items():cv2.imwrite(str(D/f'T12_{state}_bgr.png'),x['image'])
j={'source_session':str(s),'scope':'Same saved-viewpoint diagnostic replay, not independent held-out evaluation or a grasp test. No arm/base commands.','warmup_excluded_sim_seconds':5,'classification':'actual interpolated finger positions: closed<2mm; open>38mm; transition retained separately','truth':'independent source-time body/object poses transformed into physical base_link=base_footprint (URDF fixed identity), not AMCL/evaluator truth in runtime','summary':summary,'frames':rows,'representative_images':{k:v['frame'] for k,v in pictures.items()}};(D/'T12_observation_comparison.json').write_text(json.dumps(j,indent=2)+'\n');print(summary)
