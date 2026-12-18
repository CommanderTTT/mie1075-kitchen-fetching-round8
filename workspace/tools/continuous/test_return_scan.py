#!/usr/bin/env python3
"""Strict saved-return-scan proposal; diagnostic only, never control or GT seed."""
import json,sys,math,time,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[2];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.checkpoint_geometry import propose_checkpoint
from perception_stage2.laser_reference import static_visual_segments
from perception_stage2.docking import Docking
from concurrent.futures import ProcessPoolExecutor
raw=Path(json.load(open(R/'log/continuous_stove_delivery/20261029_011738/P15_full_three_item_A/session.json'))['session']);rows=[json.loads(x) for x in (raw/'continuous_journal/laser_scans.jsonl').open()];rows=[x for x in rows if len(x['transforms'])==2 and x['sim']>379];selected=rows[-3:];boxes=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes']
def segments():
 seg=[]
 for b in boxes:
  x,y,z=b['center'];sx,sy,sz=b['size']
  if not z-sz/2<=.35<=z+sz/2:continue
  corners=np.array([[x-sx/2,y-sy/2],[x+sx/2,y-sy/2],[x+sx/2,y+sy/2],[x-sx/2,y+sy/2]])
  seg.extend([[corners[i],corners[(i+1)%4]] for i in range(4)])
 return np.asarray(seg)
class Bounds:
 def get_parameter(self,key):
  class P:value=True
  return P()
Bounds.boxes=boxes
safe=lambda q:Docking.footprint_safe(Bounds(),q)
def run(row):
 m=row['msg'];tf=row['transforms']['map<-base_footprint']['transform'];prior=np.array([tf['translation']['x'],tf['translation']['y'],Rotation.from_quat([tf['rotation'][k] for k in ['x','y','z','w']]).as_euler('xyz')[2]]);lt=next(v['transform'] for k,v in row['transforms'].items() if k.startswith('base_footprint<-'));laser=np.array([lt['translation']['x'],lt['translation']['y'],Rotation.from_quat([lt['rotation'][k] for k in ['x','y','z','w']]).as_euler('xyz')[2]]);r=np.asarray(m['ranges']);angles=m['angle_min']+np.arange(len(r))*m['angle_increment'];idx=np.flatnonzero(np.isfinite(r)&(r>.26)&(r<6))[::3];c,s=np.cos(laser[2]),np.sin(laser[2]);local=np.c_[r[idx]*np.cos(angles[idx]),r[idx]*np.sin(angles[idx])]@np.array([[c,s],[-s,c]])+laser[:2];extra,_=static_visual_segments(R/'log/continuous_stove_delivery/20261029_011738/P15_full_three_item_A/scene/world.sdf');segs=np.concatenate([segments(),extra]);starts=segs[:,0];delta=segs[:,1]-segs[:,0];lens=np.sum(delta**2,axis=1);begin=time.monotonic()
 try:q,report=propose_checkpoint(local,starts,delta,lens,prior,[4.5,3.18,math.pi/2],safe,laser[:2],yaw_seed_offsets=(0.,-.15,.15));return {'sim':row['sim'],'passed':True,'pose':q.tolist(),'prior':prior.tolist(),'report':report,'wall_s':time.monotonic()-begin}
 except Exception as e:return {'sim':row['sim'],'passed':False,'reason':str(e),'candidates':getattr(e,'candidates',[]),'prior':prior.tolist(),'wall_s':time.monotonic()-begin}
if __name__=='__main__':
 with ProcessPoolExecutor(max_workers=3) as pool:result=list(pool.map(run,selected))
 out=R/'log/continuous_stove_delivery/20261029_011738/P15_saved_return_proposal.json';assert not out.exists();out.write_text(json.dumps({'no_motion':True,'no_truth_inputs':True,'same_existing_strict_helper':True,'records':result},indent=2));print([(x['sim'],x['passed'],x.get('reason'),x.get('pose')) for x in result])
