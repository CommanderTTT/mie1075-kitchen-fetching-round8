#!/usr/bin/env python3
"""Offline laser-to-physical-kitchen fit; simulator truth is evaluation only.
No ROS publishers, TF changes, navigation or motion commands.
"""
import argparse,json,math
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
def pose(t):
 t=t['transform'];q=t['rotation'];return np.array([t['translation']['x'],t['translation']['y'],Rotation.from_quat([q[k] for k in ['x','y','z','w']]).as_euler('xyz')[2]])
def xy(points,q):
 c,s=np.cos(q[2]),np.sin(q[2]);return points@np.array([[c,s],[-s,c]])+q[:2]
scans=json.loads((a.session/'laser_scans.json').read_text());tfs=json.loads((a.session/'tf_snapshots.json').read_text());scene=json.loads((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());boxes=[]
for b in scene['boxes']:
 x,y,z=b['center'];sx,sy,sz=b['size']
 if z-sz/2<=.352<=z+sz/2:boxes.append([x-sx/2,y-sy/2,x+sx/2,y+sy/2])
segments=[]
for x0,y0,x1,y1 in boxes:
 for u,v in [([x0,y0],[x1,y0]),([x1,y0],[x1,y1]),([x1,y1],[x0,y1]),([x0,y1],[x0,y0])]:segments.append([u,v])
segments=np.array(segments);starts=segments[:,0];delta=segments[:,1]-starts;lens=np.sum(delta**2,axis=1)
def distances(points):
 d=points[:,None,:]-starts[None,:,:];alpha=np.clip(np.sum(d*delta[None,:,:],axis=2)/lens,0,1);nearest=starts[None,:,:]+alpha[:,:,None]*delta[None,:,:];return np.sqrt(np.min(np.sum((points[:,None,:]-nearest)**2,axis=2),axis=1))
rows=[]
for scan in scans[-8::2]:
 tf=min(tfs,key=lambda t:abs(t['wall']-scan['wall']))['transforms']
 if not {'map<-base_footprint','base_footprint<-front_laser_link'}<=tf.keys():continue
 initial=pose(tf['map<-base_footprint']);laser=pose(tf['base_footprint<-front_laser_link']);m=scan['msg'];ranges=np.array(m['ranges']);angles=m['angle_min']+np.arange(len(ranges))*m['angle_increment'];mask=np.isfinite(ranges)&(ranges>.26)&(ranges<6.);indices=np.flatnonzero(mask)[::3];local=xy(np.stack([ranges[indices]*np.cos(angles[indices]),ranges[indices]*np.sin(angles[indices])],axis=1),laser)
 if len(local)<20:continue
 def residual(q):return distances(xy(local,q))
 best=None
 for offset in [-.4,-.2,0,.2,.4]:
  seed=initial+np.array([0,offset,0]);fit=least_squares(residual,seed,bounds=(initial-[.3,.6,.3],initial+[.3,.6,.3]),loss='soft_l1',f_scale=.025,max_nfev=100)
  error=residual(fit.x);score=float(np.mean(np.minimum(error,.2)**2))
  if best is None or score<best[0]:best=(score,fit,error)
 score,fit,error=best;raw=residual(initial);rows.append({'wall':scan['wall'],'initial_map_base':initial.tolist(),'scan_fit_map_base':fit.x.tolist(),'points':len(local),'initial_median_surface_error_m':float(np.median(raw)),'fit_median_surface_error_m':float(np.median(error)),'fit_inlier_fraction_3cm':float(np.mean(error<.03)),'fit_boundary_hit':bool(np.any(np.abs(fit.x-initial) > np.array([.29,.59,.29])))})
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps({'scene_height_m':.352,'method':'robust point-to-physical-box-surfaces, initial TF bounded search; no truth input','results':rows},indent=2)+'\n');print(a.output)
