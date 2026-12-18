#!/usr/bin/env python3
"""Independent source-time held-model audit; never an input to robot control."""
import json,math,sys,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.optimize import minimize_scalar
from stage3_evidence_time import source_sim
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/v2_validation_20261027';out=[]
def stamp(h):return h['sec']+h['nanosec']*1e-9
def mat(p,q):
 a=np.eye(4);a[:3,3]=[p[k] for k in 'xyz'];a[:3,:3]=Rotation.from_quat([q.get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]).as_matrix();return a
for row in json.load(open(D/'trials.json')):
 if row['kind']!='mission' or row['status']!='finished':continue
 s=Path(row['session']);load=lambda n:json.load(open(s/(n+'.json')));clock=np.array(load('clock'));feedback=load('feedback');snaps=[x for x in load('tf_snapshots') if 'base_footprint<-ur5e_tool0' in x['transforms']];truth={}
 for packet in load('poses_ground_truth'):
  t=source_sim(packet);e={x['name']:x for x in packet['data']}
  if t is not None and {'mobile_manipulator','workpiece'}<=e.keys():truth[t]=e
 ts=np.array(sorted(truth));positions={};rotations={}
 for name in ['mobile_manipulator','workpiece']:
  positions[name]=np.array([[truth[t][name]['position'][k] for k in 'xyz'] for t in ts]);rotations[name]=Slerp(ts,Rotation.from_quat([[truth[t][name]['orientation'].get(k,1 if k=='w' else 0) for k in ['x','y','z','w']] for t in ts]))
 grip=load('gripper_states');gs=np.array([stamp(x['msg']['header']['stamp']) for x in grip]);gp=np.array([x['msg']['feedback']['positions'] for x in grip])
 for phase in ['NAVIGATE_TO_PLACE','PREPARE_PLACE','VERIFY_HIGH_PAYLOAD']:
  events=[x['wall'] for x in feedback if x['msg']['current_step']==phase]
  if not events:continue
  desired=np.interp(events[0],clock[:,0],clock[:,1])+.1;snap=min(snaps,key=lambda x:abs(stamp(x['transforms']['base_footprint<-ur5e_tool0']['header']['stamp'])-desired));tf=snap['transforms']['base_footprint<-ur5e_tool0'];tm=stamp(tf['header']['stamp'])
  if not ts[0]<=tm<=ts[-1]:continue
  world={}
  for name in positions:
   a=np.eye(4);a[:3,3]=[np.interp(tm,ts,positions[name][:,k]) for k in range(3)];a[:3,:3]=rotations[name](tm).as_matrix();world[name]=a
  rel=np.linalg.inv(world['mobile_manipulator']@mat(tf['transform']['translation'],tf['transform']['rotation']))@world['workpiece'];fingers=np.array([np.interp(tm,gs,gp[:,k]) for k in range(2)]);nom=np.array([.12,(fingers[0]-fingers[1])/2,.055]);axis=rel[:3,2]
  def radial(theta,z):
   p=rel[:3,:3]@np.array([.03*math.cos(theta),.03*math.sin(theta),z])+rel[:3,3];return np.linalg.norm((p-nom)[1:])-.03
  values=[]
  for z in [-.2,.2]:
   theta=np.linspace(0,2*math.pi,360,endpoint=False);i=int(np.argmax([radial(a,z) for a in theta]));f=minimize_scalar(lambda a:-radial(a,z),bounds=(theta[i]-math.pi/180,theta[i]+math.pi/180),method='bounded');values.append(-f.fun)
  axial=max(abs(rel[0,3]-nom[0]+v*.2*axis[0])+.03*math.sqrt(max(0,1-axis[0]**2))-.2 for v in [-1,1]);out.append({'id':row['id'],'phase':phase,'source_sim':tm,'snapshot_target_delta_sim_s':tm-desired,'actual_tilt_deg':math.degrees(math.acos(np.clip(abs(world['workpiece'][2,2]),0,1))),'relative_axis_error_deg':math.degrees(math.acos(np.clip(abs(axis[0]),0,1))),'center_error_mm':np.linalg.norm(rel[:3,3]-nom)*1000,'radial_required_mm':max(values)*1000,'axial_required_mm':axial*1000,'existing20mm5mm_covers_this_actual_snapshot':bool(max(values)<=.02 and axial<=.005)})
(D/'payload_model_audit.json').write_text(json.dumps({'data_use':'OFFLINE independent evaluation ONLY; nominal h12 model before supported calibration; no ground truth enters runtime','future_relative_motion_bound_proven':False,'snapshots':out},indent=2)+'\n')
with (D/'payload_model_audit.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=out[0],lineterminator='\n');w.writeheader();w.writerows(out)
print([(x['id'],x['phase'],round(x['radial_required_mm'],2),x['existing20mm5mm_covers_this_actual_snapshot']) for x in out])
