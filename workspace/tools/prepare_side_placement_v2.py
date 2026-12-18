#!/usr/bin/env python3
"""Independent high-held initialization, no runtime teleport/weld/pose control."""
import argparse,json,subprocess,sys,math,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from short_object_fk import transforms
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--source',type=Path,required=True);p.add_argument('--grasp-height',type=float,default=0.);p.add_argument('--dock-y',type=float,default=-3.20);p.add_argument('--wrist1-turn',type=int,choices=[0,1],default=0);p.add_argument('--goal-y',type=float,default=-3.82);p.add_argument('--goal-yaw',type=float,default=math.pi/2);p.add_argument('--goal-pitch',type=float,default=0.);p.add_argument('--precise',action='store_true');p.add_argument('--class',dest='cls',choices=['salt_jar','mustard_bottle','tea_box'],required=True);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R) and not out.exists();subprocess.run([sys.executable,str(R/'tools/prepare_short_grasp_fixture.py'),'--output',str(out),'--class',a.cls,'--style','side'],check=True);manifest=json.load(open(out/'manifest.json'));spec=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][a.cls];states=json.load(open(a.source/'joint_states.json'));q={}
for item in states:q.update(dict(zip(item['msg']['name'],item['msg']['position'])))
q['ur5e_wrist_1_joint']+=a.wrist1_turn*2*math.pi
assert abs(q['ur5e_wrist_1_joint'])<2*math.pi
assert a.dock_y>=-3.217354,'Base safety volume would overlap delivery furniture'
center=(q['finger_left_joint']-q['finger_right_joint'])/2;q['finger_left_joint']=spec['closing_position']+center;q['finger_right_joint']=spec['closing_position']-center
robot=E.parse(out/'robot.urdf')
for j in robot.findall('ros2_control/joint'):
 if j.get('name') not in q:continue
 for interface in j.findall('command_interface')+j.findall('state_interface'):
  if interface.get('name')=='position':
   value=interface.find("param[@name='initial_value']")
   if value is None:value=E.SubElement(interface,'param',name='initial_value')
   value.text=str(q[j.get('name')])
robot.write(out/'robot.urdf',encoding='unicode',xml_declaration=True);base=np.eye(4);base[:3,3]=[4.5,a.dock_y,.0015];base[:3,:3]=Rotation.from_euler('z',-math.pi/2).as_matrix();relative=np.eye(4);relative[:3,3]=[a.grasp_height,center,.055];relative[:3,:3]=Rotation.from_euler('y',-math.pi/2).as_matrix();
if spec.get('shape')=='box':
 from saved_kitchen_attachment import saved_attachment,pose_matrix
 recorded,attachment_source=saved_attachment(a.source);relative=pose_matrix(recorded['object']['pose']);relative[1,3]=center;manifest['initial_attachment_source']=attachment_source;manifest['initial_relative_object_pose']=recorded['object']['pose']
pose=base@transforms(robot.getroot(),q)['ur5e_tool0']@relative;xyz=pose[:3,3].tolist();rpy=Rotation.from_matrix(pose[:3,:3]).as_euler('xyz').tolist();world=E.parse(out/'world.sdf');world.find(f"world/model[@name='{a.cls}']/pose").text=' '.join(map(str,xyz+rpy));world.write(out/'world.sdf',encoding='unicode',xml_declaration=True);nav=yaml.safe_load((out/'nav2_params.yaml').read_text());nav['amcl']['ros__parameters']['initial_pose'].update(x=4.5,y=a.dock_y,yaw=-math.pi/2);(out/'nav2_params.yaml').write_text(yaml.safe_dump(nav,sort_keys=False));manifest.update(mode='focused_side_placement',grasp_height_offset=a.grasp_height,release_object_pose=([4.5,a.goal_y,.38+spec['height']/2,0.,a.goal_pitch,a.goal_yaw] if a.goal_pitch else [4.5,a.goal_y,.38+spec['height']/2,a.goal_yaw]),precise_collision=a.precise,initial_wrist1_expected=q['ur5e_wrist_1_joint'],require_upright_payload=True,robot_spawn=[4.5,a.dock_y,.0015,0,0,-math.pi/2],initial_arm={k:v for k,v in q.items() if k.startswith('ur5e_') or k.startswith('finger_')},object_setup_world=xyz,object_setup_rpy=rpy,initialization_policy='recorded robot joints + class-calibrated relative geometry only; initial grasp preload equals validated closing target, physics must establish real contacts; no runtime pose/reset/weld',source_robot_feedback=str(a.source),gui_config='stage3_release_closeup_gui.config');(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');print(out)
