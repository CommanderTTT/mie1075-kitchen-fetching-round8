#!/usr/bin/env python3
"""Independent recorded physics/TF held-model comparison, never runtime input."""
import argparse,json,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_execution_20261027';p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--evidence-root',type=Path,default=D);p.add_argument('--output-root',type=Path);a=p.parse_args();D=a.evidence_root.resolve();assert D.is_relative_to(R/'docs/verification');trial=next(v for v in json.load(open(D/'trials.json')) if v['id']==a.id);s=Path(trial['session']);cls=json.load(open(s/'manifest.json'))['target_class'];spec=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][cls];style=json.load(open(s/'manifest.json')).get('grasp_style','side')
def stamp(h):return float(h.get('sec',0))+float(h.get('nanosec',h.get('nsec',0)))*1e-9
truth={}
for f in json.load(open(s/'poses_ground_truth.json')):
 e={v['name']:v for v in f['data']}
 if {'mobile_manipulator',cls}<=e.keys():truth[stamp(f['header']['stamp'])]=e
ts=np.array(sorted(truth));pos={};rot={}
if len(ts)<2:
 folder=(a.output_root.resolve() if a.output_root else D)/a.id;folder.mkdir(parents=True,exist_ok=True);result={'summary':{'trial':a.id,'samples':0,'status':'INSUFFICIENT_PAIRED_ROBOT_OBJECT_EVIDENCE','physical_pose_not_inferred':True},'samples':[]};(folder/'held_model_audit.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result['summary']));sys.exit(0)
for name in ['mobile_manipulator',cls]:
 pos[name]=np.array([[truth[t][name]['position'].get(k,0.) for k in 'xyz'] for t in ts]);rot[name]=Slerp(ts,Rotation.from_quat([[truth[t][name]['orientation'].get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']] for t in ts]))
def matrix(p,q):
 m=np.eye(4);m[:3,3]=[p.get(k,0.) for k in 'xyz'];m[:3,:3]=Rotation.from_quat([q.get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]).as_matrix();return m
clock=np.array(json.load(open(s/'clock.json')));events=json.load(open(s/'feedback.json'));lift=next((v['wall'] for v in events if v['msg']['current_step']==('REFRESH_PAYLOAD' if trial['kind']=='placement' else 'LIFT')),None);start=float(np.interp(lift,clock[:,0],clock[:,1])) if lift else math.inf;g=json.load(open(s/'gripper_states.json'));gt=np.array([stamp(v['msg']['header']['stamp']) for v in g]);gp=np.array([v['msg']['feedback']['positions'] for v in g]);rows=[];theta=np.linspace(0,2*math.pi,720,endpoint=False);surface=np.concatenate([np.c_[spec['radius']*np.cos(theta),spec['radius']*np.sin(theta),np.full(len(theta),z)] for z in [-spec['height']/2,spec['height']/2]])
# Object/tool motion after opening is deliberate detachment, not held slip.
release_support=next((v['wall'] for v in events if v['msg']['current_step']=='REFRESH_SUPPORTED_PAYLOAD'),None)
opening=next((v['wall'] for v in events if release_support is not None and v['wall']>release_support and v['msg']['current_step']=='EXECUTE_PLACE'),None)
end=float(np.interp(opening,clock[:,0],clock[:,1])) if opening is not None else math.inf
for snap in json.load(open(s/'tf_snapshots.json')):
 tf=snap['transforms'].get('base_footprint<-ur5e_tool0')
 if not tf:continue
 t=stamp(tf['header']['stamp'])
 if not ts[0]<=t<=ts[-1] or t<start or t>=end:continue
 world={}
 for name in pos:
  m=np.eye(4);m[:3,3]=[np.interp(t,ts,pos[name][:,k]) for k in range(3)];m[:3,:3]=rot[name](t).as_matrix();world[name]=m
 rel=np.linalg.inv(world['mobile_manipulator']@matrix(tf['transform']['translation'],tf['transform']['rotation']))@world[cls];fingers=np.array([np.interp(t,gt,gp[:,k]) for k in range(2)]);nom=np.array([float(json.load(open(s/'manifest.json')).get('grasp_height_offset',0.)) if style=='side' else 0.,(fingers[0]-fingers[1])/2,spec['top_tcp_offset_m'] if style=='top' else .055]);axis_index=2 if style=='top' else 0;radial_indices=[0,1] if style=='top' else [1,2];points=surface@rel[:3,:3].T+rel[:3,3];rad=float(np.max(np.linalg.norm((points-nom)[:,radial_indices],axis=1))-spec['radius']);ax=float(np.max(np.abs((points-nom)[:,axis_index]))-spec['height']/2);rows.append({'sim':t,'center_error_mm':float(np.linalg.norm(rel[:3,3]-nom)*1000),'relative_axis_error_deg':math.degrees(math.acos(np.clip(abs(rel[axis_index,2]),0,1))),'radial_required_mm':rad*1000,'axial_required_mm':ax*1000,'relative_xyz':rel[:3,3].tolist(),'relative_quaternion_xyzw':Rotation.from_matrix(rel[:3,:3]).as_quat().tolist(),'directed_axis_error_deg':math.degrees(math.acos(np.clip(-rel[axis_index,2],-1,1))),'object_world_tilt_deg':math.degrees(math.acos(np.clip(world[cls][2,2],-1,1)))})
summary={'trial':a.id,'samples':len(rows),'held_window_start_sim':start if math.isfinite(start) else None,'held_window_end_sim':end if math.isfinite(end) else None,'source_time_matching':True,'grasp_style':style,'nominal_only_not_runtime_pose_measurement':True,'max_center_error_mm':max([v['center_error_mm'] for v in rows],default=None),'max_directed_axis_error_deg':max([v['directed_axis_error_deg'] for v in rows],default=None),'max_axis_error_deg':max([v['relative_axis_error_deg'] for v in rows],default=None),'max_radial_required_mm':max([v['radial_required_mm'] for v in rows],default=None),'max_axial_required_mm':max([v['axial_required_mm'] for v in rows],default=None),'last':rows[-1] if rows else None,'policy':'independent diagnostic only; no Gazebo truth supplied to runtime; discrete TF snapshots do not bound unobserved inter-sample slip'}
folder=(a.output_root.resolve() if a.output_root else D)/a.id;folder.mkdir(parents=True,exist_ok=True);(folder/'held_model_audit.json').write_text(json.dumps({'summary':summary,'samples':rows},indent=2)+'\n');print(json.dumps(summary,indent=2))
