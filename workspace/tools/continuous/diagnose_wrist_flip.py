#!/usr/bin/env python3
"""URDF FK diagnosis only; not collision or physical execution proof."""
import json,math,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[2];robot=E.parse(R/'log/continuous_stove_delivery/20261029_011738/P08_salt_counter_safe_approach/scene/robot.urdf');joints={j.find('child').get('link'):j for j in robot.findall('joint')};names=['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
def fk(q):
 values=dict(zip(names,q));chain=[];link='ur5e_tool0'
 while link in joints:j=joints[link];chain.append(j);link=j.find('parent').get('link')
 T=np.eye(4)
 for j in reversed(chain):
  origin=j.find('origin');A=np.eye(4)
  if origin is not None:A[:3,3]=list(map(float,origin.get('xyz','0 0 0').split()));A[:3,:3]=Rotation.from_euler('xyz',list(map(float,origin.get('rpy','0 0 0').split()))).as_matrix()
  T=T@A
  if j.get('type') in ['revolute','continuous']:
   axis=np.array(list(map(float,j.find('axis').get('xyz').split())));A=np.eye(4);A[:3,:3]=Rotation.from_rotvec(axis*values.get(j.get('name'),0)).as_matrix();T=T@A
 return T
source=R/'log/grasp_stage3/runtime/session_20261028_133055_182984';scene=yaml.safe_load(sorted(source.glob('kitchen_placement_*_scene.yaml'))[0].read_text());v=dict(zip(scene['robot_state']['joint_state']['name'],scene['robot_state']['joint_state']['position']));q=np.array([v[n] for n in names]);rel=scene['robot_state']['attached_collision_objects'][0]['object']['pose']['orientation'];Rrel=Rotation.from_quat([rel[k] for k in ['x','y','z','w']]).as_matrix();report=[]
for sign in [1,-1]:
 mid=q.copy();mid[0]=-math.pi/2;mid[3]=-mid[1]-mid[2];mid[4]=0.;mid[5]=-math.pi/2;rows=[]
 for alpha in np.linspace(0,1,101):
  state=mid.copy();state[3]-=sign*math.pi*alpha;state[5]+=sign*math.pi*alpha;T=fk(state);axis=T[:3,:3]@Rrel[:,2];rows.append({'alpha':float(alpha),'xyz':T[:3,3].tolist(),'object_tilt_deg':math.degrees(math.acos(np.clip(axis[2],-1,1)))})
 report.append({'direction':sign,'maximum_fk_object_tilt_deg':max(x['object_tilt_deg'] for x in rows),'mid_joints':mid.tolist(),'samples':rows})
out=R/'docs/verification/continuous_stove_delivery/20261029_011738/wrist_family_diagnosis.json';out.write_text(json.dumps({'kind':'URDF FK, no collision or physical proof','source_scene':str(source),'source_joints':q.tolist(),'source_object_tilt_deg':math.degrees(math.acos(np.clip((fk(q)[:3,:3]@Rrel[:,2])[2],-1,1))),'results':report},indent=2));print([(x['direction'],x['maximum_fk_object_tilt_deg']) for x in report])
