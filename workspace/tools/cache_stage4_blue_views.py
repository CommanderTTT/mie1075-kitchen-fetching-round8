#!/usr/bin/env python3
"""Reuse ONLY three approved views. Exact URDF FK for visibility/occlusion ranking."""
import json,subprocess,xml.etree.ElementTree as E,itertools
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];robot=E.fromstring(subprocess.check_output(['xacro',str(R/'src/mobile_manipulator_description/urdf/mobile_manipulator.gazebo.xacro')]));joints={j.find('child').get('link'):j for j in robot.findall('joint')};approved=json.load(open(R/'docs/verification/stage4/active_vision_20261026/selected_views.json'));names=list(approved['start_joints']);rows=[]
for item in approved['selected']:
 q=dict(zip(names,item['joints']));q.update(finger_left_joint=.04,finger_right_joint=.04);cache={}
 def fk(link):
  if link in cache:return cache[link]
  if link not in joints:return np.eye(4)
  j=joints[link];o=j.find('origin');t=np.eye(4)
  if o is not None:t[:3,3]=list(map(float,o.get('xyz','0 0 0').split()));t[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy','0 0 0').split()))).as_matrix()
  if j.get('type')!='fixed':
   ax=j.find('axis');axis=np.array(list(map(float,ax.get('xyz','1 0 0').split()))) if ax is not None else np.array([1.,0,0]);motion=np.eye(4);val=q.get(j.get('name'),0)
   if j.get('type')=='prismatic':motion[:3,3]=axis*val
   else:motion[:3,:3]=Rotation.from_rotvec(axis*val).as_matrix()
   t=t@motion
  cache[link]=fk(j.find('parent').get('link'))@t;return cache[link]
 cam=fk('wrist_camera_depth_optical_frame');assert np.max(abs(cam[:3,3]-item['camera_T_base']['translation']))<1e-8;assert np.max(abs(cam[:3,:3]-item['camera_T_base']['rotation']))<1e-8
 inv=np.linalg.inv(fk('base_link'));fingerboxes=[]
 for link in ['finger_left','finger_right']:
  c=robot.find(f"link[@name='{link}']/collision");o=c.find('origin');origin=np.eye(4);origin[:3,3]=list(map(float,o.get('xyz').split()));origin[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy').split()))).as_matrix();size=list(map(float,c.find('geometry/box').get('size').split()));fingerboxes.append({'transform':(inv@fk(link)@origin).tolist(),'size':size})
 rows.append({'id':item['id'],'joints':item['joints'],'camera_T_base_link':(inv@cam).tolist(),'fingers':fingerboxes,'reference_roundtrip_dense_states':item['dense_checked_states']})
(R/'config/stage4/blue_view_cache_20261026.json').write_text(json.dumps({'frame':'base_link','approved_reference':'docs/verification/stage4/active_vision_20261026/selected_views.json','views':rows,'fk_max_tolerance_m':1e-8},indent=2)+'\n')
