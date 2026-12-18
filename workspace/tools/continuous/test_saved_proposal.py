#!/usr/bin/env python3
"""Unchanged checkpoint proposal on saved real scans with synthetic prior bias.
No world initialization or control. Does not count as an online correction.
"""
import os,sys,json
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[2];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.checkpoint_geometry import propose_checkpoint
from perception_stage2.laser_reference import static_visual_segments
from scipy.spatial.transform import Rotation
raw=Path(json.load(open(R/'log/continuous_stove_delivery/20261029_011738/P06_carrying_laser/session.json'))['session']);rows=[json.loads(x) for x in (raw/'continuous_journal/laser_scans.jsonl').read_text().splitlines()];row=next(x for x in reversed(rows) if len(x['transforms'])==2);m=row['msg'];tf=row['transforms']['map<-base_footprint']['transform'];prior=np.array([tf['translation']['x'],tf['translation']['y'],Rotation.from_quat([tf['rotation'][k] for k in ['x','y','z','w']]).as_euler('xyz')[2]]);lt=next(v['transform'] for k,v in row['transforms'].items() if k.startswith('base_footprint<-'));laser=np.array([lt['translation']['x'],lt['translation']['y'],Rotation.from_quat([lt['rotation'][k] for k in ['x','y','z','w']]).as_euler('xyz')[2]]);ranges=np.array(m['ranges']);angles=m['angle_min']+np.arange(len(ranges))*m['angle_increment'];idx=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3];c,s=np.cos(laser[2]),np.sin(laser[2]);local=np.c_[ranges[idx]*np.cos(angles[idx]),ranges[idx]*np.sin(angles[idx])]@np.array([[c,s],[-s,c]])+laser[:2];segments,_=static_visual_segments(R/'log/continuous_stove_delivery/20261029_011738/P06_carrying_laser/scene/world.sdf');starts=segments[:,0];delta=segments[:,1]-segments[:,0];lens=(delta**2).sum(axis=1)
# Import the original exact footprint method through a light adapter.
from perception_stage2.docking import Docking
class Bounds:
 boxes=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes']
 def get_parameter(self,key):
  class P:value=True
  return P()
safe=lambda q:Docking.footprint_safe(Bounds(),q)
records=[]
for bias in [[0.,0.,0.],[.30,.45,.06],[-.30,-.45,-.06]]:
 initial=prior+np.array(bias);known=initial.copy()
 try:
  q,report=propose_checkpoint(local,starts,delta,lens,initial,known,safe,laser[:2],yaw_seed_offsets=(0.,-.15,.15));records.append({'bias':bias,'passed':True,'pose':q.tolist(),'original_reference_difference_xy_m':float(np.linalg.norm(q[:2]-prior[:2])),'report':report})
 except Exception as e:records.append({'bias':bias,'passed':False,'reason':str(e),'candidates':getattr(e,'candidates',[])})
p=R/'log/continuous_stove_delivery/20261029_011738/saved_proposal_test.json';p.write_text(json.dumps({'test_kind':'saved real LiDAR with synthetic localization prior bias; no motion; no GT seeds','records':records},indent=2));print([(x['bias'],x['passed'],x.get('original_reference_difference_xy_m'),x.get('reason')) for x in records])
