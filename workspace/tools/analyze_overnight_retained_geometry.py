#!/usr/bin/env python3
"""Exact-source-time retained-cylinder oracle, offline evaluation ONLY."""
import json,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.optimize import minimize_scalar
from stage3_evidence_time import source_sim
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/overnight_reliability_speed';row=next(x for x in json.load(open(D/'trials.json')) if x['id']=='T14_v2_openview_transport');S=Path(row['session']);load=lambda n:json.load(open(S/(n+'.json')));end=load('outcome')['finished_sim'];clock=np.array(load('clock'))
def stamp(h):return h['sec']+h['nanosec']*1e-9
snaps=load('tf_snapshots');snap=min([x for x in snaps if 'base_footprint<-ur5e_tool0' in x['transforms'] and 'map<-base_footprint' in x['transforms']],key=lambda x:abs(stamp(x['transforms']['base_footprint<-ur5e_tool0']['header']['stamp'])-(end+1.)))
tf=snap['transforms']['base_footprint<-ur5e_tool0'];tm=stamp(tf['header']['stamp']);truth={}
for x in load('poses_ground_truth'):
 t=source_sim(x);e={a['name']:a for a in x['data']}
 if t is not None and {'workpiece','mobile_manipulator'}<=e.keys():truth[t]=e
ts=np.array(sorted(truth))
def mat(pos,q):
 a=np.eye(4);a[:3,:3]=Rotation.from_quat([q.get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]).as_matrix();a[:3,3]=[pos[k] for k in 'xyz'];return a
def body(name):
 pp=np.array([[truth[t][name]['position'][k] for k in 'xyz'] for t in ts]);rr=Rotation.from_quat([[truth[t][name]['orientation'].get(k,1 if k=='w' else 0) for k in ['x','y','z','w']] for t in ts]);a=np.eye(4);a[:3,3]=[np.interp(tm,ts,pp[:,k]) for k in range(3)];a[:3,:3]=Slerp(ts,rr)(tm).as_matrix();return a
B=body('mobile_manipulator');O=body('workpiece');T=B@mat(tf['transform']['translation'],tf['transform']['rotation']);rel=np.linalg.inv(T)@O;grip=load('gripper_states');gt=np.array([stamp(x['msg']['header']['stamp']) for x in grip]);gp=np.array([x['msg']['feedback']['positions'] for x in grip]);fingers=np.array([np.interp(tm,gt,gp[:,k]) for k in range(2)]);nom=np.array([.12,(fingers[0]-fingers[1])/2,.055]);axis=rel[:3,2];radius=.03;height=.4
points=[];radial=[]
def radial_extra(theta,z):
 p=rel[:3,:3]@np.array([radius*math.cos(theta),radius*math.sin(theta),z])+rel[:3,3];return float(np.linalg.norm((p-nom)[1:])-radius)
for z in [-.2,.2]:
 angles=np.linspace(0,2*math.pi,1440,endpoint=False);v=[radial_extra(t,z) for t in angles];i=int(np.argmax(v));opt=minimize_scalar(lambda t:-radial_extra(t,z),bounds=(angles[i]-2*math.pi/1440,angles[i]+2*math.pi/1440),method='bounded',options={'xatol':1e-13});radial.append(-opt.fun)
axial=max(abs(rel[0,3]-nom[0]+s*.2*axis[0])+.03*math.sqrt(max(0,1-axis[0]**2))-.2 for s in [-1,1]);tilt=math.degrees(math.acos(np.clip(abs(O[2,2]),0,1)));arm=load('controller_states');at=np.array([stamp(x['msg']['header']['stamp']) for x in arm]);ap=np.array([x['msg']['feedback']['positions'] for x in arm]);joints={name:float(np.interp(tm,at,ap[:,k])) for k,name in enumerate(arm[0]['msg']['joint_names'])};estimate=snap['transforms']['map<-base_footprint']['transform'];estimated=mat(estimate['translation'],estimate['rotation']);out={'session':str(S),'source_sim':tm,'action_finished_sim':end,'actual_body_world_matrix':B.tolist(),'runtime_estimated_body_map_matrix':estimated.tolist(),'object_pose_tool_matrix':rel.tolist(),'nominal_center_tool':nom.tolist(),'center_difference_tool_mm':((rel[:3,3]-nom)*1000).tolist(),'center_error_mm':float(np.linalg.norm(rel[:3,3]-nom)*1000),'actual_tilt_deg':tilt,'actual_relative_axis_tool':axis.tolist(),'required_radial_envelope_mm':max(radial)*1000,'required_axial_envelope_mm':axial*1000,'existing_radial_envelope_mm':20,'existing_axial_envelope_mm':5,'existing_envelope_covers_actual':bool(max(radial)<=.020 and axial<=.005),'free_static_tipping_limit_deg':math.degrees(math.atan(.03/.2)),'free_static_upright_margin_deg':math.degrees(math.atan(.03/.2))-tilt,'fingers_actual_m':fingers.tolist(),'maximum_center_preserving_opening_m':.13-abs(fingers[0]-fingers[1]),'initial_arm_actual':joints,'data_use':'OFFLINE independent evaluation only; never used as runtime targets, transforms, or hidden control inputs','warning':'One recorded held state; fixed-relative-transform collision replay cannot prove later physical relative motion or post-release stability.'};(D/'T14_retained_geometry.json').write_text(json.dumps(out,indent=2)+'\n');print({k:v for k,v in out.items() if k not in ['object_pose_tool_matrix','actual_body_world_matrix','runtime_estimated_body_map_matrix','initial_arm_actual']})
