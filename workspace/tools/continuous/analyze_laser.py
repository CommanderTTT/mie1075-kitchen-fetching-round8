#!/usr/bin/env python3
"""Saved-scan map-reference comparison, identical gates; no robot commands/GT seeds."""
import argparse,json,math,sys,concurrent.futures
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[2];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.laser_reference import static_visual_segments
from perception_stage2.laser_geometry import ExactSegmentResidual
from perception_stage2.visible_laser_geometry import first_hit_consistency
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--workers',type=int,default=4);a=p.parse_args();out=a.output;raw=Path(json.load(open(out/'session.json'))['session']);rows=[json.loads(x) for x in (raw/'continuous_journal/laser_scans.jsonl').read_text().splitlines()];rows=[x for x in rows if len(x['transforms'])==2];assert rows,'No timestamped TF/laser pairs';chosen=[rows[i] for i in sorted(set([len(rows)//2,len(rows)-2]))];boxes=json.loads((R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text())['boxes'];segments=[]
for b in boxes:
 x,y,z=b['center'];sx,sy,sz=b['size']
 if not z-sz/2<=.352<=z+sz/2:continue
 x0,y0,x1,y1=x-sx/2,y-sy/2,x+sx/2,y+sy/2;segments.extend([[[x0,y0],[x1,y0]],[[x1,y0],[x1,y1]],[[x1,y1],[x0,y1]],[[x0,y1],[x0,y0]]])
collision=np.array(segments);visual,provenance=static_visual_segments(str(out/'scene/world.sdf'));maps={'collision':collision,'collision_plus_visual':np.concatenate([collision,visual]),'visual_only':visual}
def planar(t):
 q=t['transform']['rotation'];v=t['transform']['translation'];yaw=Rotation.from_quat([q[k] for k in ['x','y','z','w']]).as_euler('xyz')[2];return np.array([v['x'],v['y'],yaw])
def transform(p,q):
 c,s=np.cos(q[2]),np.sin(q[2]);return p@np.array([[c,s],[-s,c]])+q[:2]
def safe(q):
 # Exact conservative rectangle used by the original docking node.
 c,s=np.cos(q[2]),np.sin(q[2]);corners=np.array([[x,y] for x in [-.505,.542646] for y in [-.36,.36]])@np.array([[c,s],[-s,c]])+q[:2]
 for b in boxes:
  if b['id']=='kitchen_floor':continue
  x,y,_=b['center'];sx,sy,_=b['size'];other=np.array([[x+dx*sx/2,y+dy*sy/2] for dx,dy in [(-1,-1),(-1,1),(1,1),(1,-1)]])
  separated=False
  for axis in [np.array([1.,0.]),np.array([0.,1.]),np.array([c,s]),np.array([-s,c])]:
   aa=corners@axis;bb=other@axis
   if aa.max()+.01<bb.min() or bb.max()+.01<aa.min():separated=True;break
  if not separated:return False
 return True

def task(args):
 idx,kind,row=args;m=row['msg'];initial=planar(row['transforms']['map<-base_footprint']);laser=planar(next(v for k,v in row['transforms'].items() if k.startswith('base_footprint<-')));ranges=np.array(m['ranges']);angles=m['angle_min']+np.arange(len(ranges))*m['angle_increment'];valid=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3];local=transform(np.c_[ranges[valid]*np.cos(angles[valid]),ranges[valid]*np.sin(angles[valid])],laser);ss=maps[kind];starts=ss[:,0];delta=ss[:,1]-ss[:,0];lens=(delta**2).sum(axis=1);bounds=np.array([.3,.6,.3]);result=[]
 for dx in [-.25,0,.25]:
  for dy in [-.4,-.2,0,.2,.4]:
   function=ExactSegmentResidual(local,starts,delta,lens);fit=least_squares(function.residual,initial+[dx,dy,0],jac=function.jacobian,bounds=(initial-bounds,initial+bounds),loss='soft_l1',f_scale=.025,max_nfev=80);err=function.residual(fit.x);visible=first_hit_consistency(local,starts,delta,fit.x,laser[:2]);quality=bool(np.median(err)<=.018 and np.mean(err<.03)>=.85 and np.all(abs(fit.x-initial)<=bounds*.98));footprint=safe(fit.x);result.append({'seed':[dx,dy],'pose':fit.x.tolist(),'median_error':float(np.median(err)),'inlier_fraction':float(np.mean(err<.03)),'quality':quality,'footprint_safe':footprint,'visible':visible,'accepted':quality and footprint and visible['passed']})
 return {'scan_index':idx,'sim':row['sim'],'model':kind,'prior_from_timestamped_tf':initial.tolist(),'beams':len(local),'candidates':result,'accepted_modes':sum(x['accepted'] for x in result),'original_gates_unchanged':True,'ground_truth_seed_used':False}
with concurrent.futures.ProcessPoolExecutor(max_workers=a.workers) as ex:result=list(ex.map(task,[(i,k,row) for i,row in enumerate(chosen) for k in maps]))
(out/'laser_model_comparison.json').write_text(json.dumps({'scans':len(rows),'workers':a.workers,'reference_provenance':provenance,'results':result},indent=2));print(json.dumps([{k:v for k,v in x.items() if k not in ['candidates']} for x in result],indent=2))
