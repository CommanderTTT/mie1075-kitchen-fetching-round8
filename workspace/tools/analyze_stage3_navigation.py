#!/usr/bin/env python3
"""Quantify recorded TF/physical pose errors and map scan likelihood, offline."""
from pathlib import Path
import json,argparse,math
import numpy as np,cv2
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
def planar(t):
 q=t['rotation'];return np.array([t['translation']['x'],t['translation']['y'],Rotation.from_quat([q[k] for k in ['x','y','z','w']]).as_euler('xyz')[2]])
def xy(points,q):
 c,s=np.cos(q[2]),np.sin(q[2]);return points@np.array([[c,s],[-s,c]])+q[:2]
def wrap(v):return (v+math.pi)%(2*math.pi)-math.pi
tfs=json.loads((a.session/'tf_snapshots.json').read_text());poses=json.loads((a.session/'poses_ground_truth.json').read_text());feedback=json.loads((a.session/'feedback.json').read_text());rows=[]
for step in ['PRECISION_PICKUP','NAVIGATE_TO_PLACE','PRECISION_DOCK','REFINE_DOCK','PREPARE_PLACE','EXECUTE_PLACE','STOW_ARM_PLACE','FINAL']:
 matches=[r for r in feedback if r['msg'].get('current_step')==step] if step!='FINAL' else [{'wall':tfs[-1]['wall']}]
 if not matches:continue
 wall=matches[0]['wall'];tf=min(tfs,key=lambda r:abs(r['wall']-wall));truth=[v for v in min(poses,key=lambda r:abs(r['wall']-wall))['data'] if v['name']=='mobile_manipulator'][0];pos=truth['position'];actual=planar({'translation':pos,'rotation':truth['orientation']});estimated=planar(tf['transforms']['map<-base_footprint']['transform']);desired=np.array([4.5,-3.18,-math.pi/2]);rows.append({'step_start':step,'sim':tf['sim'],'wall':wall,'estimated':estimated.tolist(),'physical':actual.tolist(),'estimate_position_error_m':float(np.linalg.norm(actual[:2]-estimated[:2])),'estimate_yaw_error_rad':wrap(actual[2]-estimated[2]),'physical_dock_position_error_m':float(np.linalg.norm(actual[:2]-desired[:2])),'physical_dock_yaw_error_rad':wrap(actual[2]-desired[2])})
# Compare wheel odometry displacement with physical displacement. Align only at
# the first recorded delivery-navigation instant; truth is evaluation only.
odometry=[]
start=next((r for r in rows if r['step_start']=='NAVIGATE_TO_PLACE'),None)
if start:
 first=min(tfs,key=lambda t:abs(t['wall']-start['wall']))
 if 'odom<-base_footprint' in first['transforms']:
  od0=planar(first['transforms']['odom<-base_footprint']['transform']);a0=np.array(start['physical']);rotation=a0[2]-od0[2]
  for row in rows:
   if row['wall']<start['wall']:continue
   sample=min(tfs,key=lambda t:abs(t['wall']-row['wall']))
   if 'odom<-base_footprint' not in sample['transforms']:continue
   od=planar(sample['transforms']['odom<-base_footprint']['transform']);pred=xy((od[:2]-od0[:2])[None,:],np.array([*a0[:2],rotation]))[0];actual=np.array(row['physical'])
   odometry.append({'step':row['step_start'],'aligned_odometry_xy':pred.tolist(),'physical_xy':actual[:2].tolist(),'displacement_error_m':float(np.linalg.norm(pred-actual[:2])),'yaw_delta_error_rad':wrap((od[2]-od0[2])-(actual[2]-a0[2]))})
# Compare map likelihood using a recorded stationary scan, and evaluation-only true pose.
scan=json.loads((a.session/'laser_scans.json').read_text())[-1];tf=min(tfs,key=lambda r:abs(r['wall']-scan['wall']))['transforms'];m=scan['msg'];r=np.array(m['ranges']);ang=m['angle_min']+np.arange(len(r))*m['angle_increment'];keep=np.isfinite(r)&(r>.26)&(r<6);laser=planar(tf['base_footprint<-front_laser_link']['transform']);points=xy(np.stack([r[keep]*np.cos(ang[keep]),r[keep]*np.sin(ang[keep])],axis=1),laser);truth=[v for v in min(poses,key=lambda r:abs(r['wall']-scan['wall']))['data'] if v['name']=='mobile_manipulator'][0];actual=planar({'translation':truth['position'],'rotation':truth['orientation']});estimate=planar(tf['map<-base_footprint']['transform']);scores={}
for name,res in [('kitchen_stage1',.05),('stage3_localization',.025)]:
 im=cv2.imread(str(ROOT/'src/mobile_manipulator_gazebo/config'/str(name+'.pgm')),0);dist=cv2.distanceTransform((im>128).astype(np.uint8),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)*res;scores[name]={}
 for mode,q in [('physical_evaluation',actual),('estimated',estimate)]:
  p=xy(points,q);cols=((p[:,0]+8)/res).astype(int);rs=((6-p[:,1])/res).astype(int);inside=(cols>=0)&(cols<im.shape[1])&(rs>=0)&(rs<im.shape[0]);errors=dist[rs[inside],cols[inside]];scores[name][mode]={'samples':len(errors),'median_endpoint_distance_m':float(np.median(errors)),'mean_endpoint_distance_m':float(np.mean(errors))}
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps({'session':str(a.session),'desired_dock':[4.5,-3.18,-math.pi/2],'phase_comparisons':rows,'aligned_wheel_odometry_evaluation':odometry,'scan_map_distance':scores,'truth_use':'evaluation only'},indent=2)+'\n');print(a.output)
