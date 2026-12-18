#!/usr/bin/env python3
"""Independent high-held initialization, no runtime teleport/weld/pose control."""
import argparse,json,subprocess,sys,math,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from short_object_fk import transforms
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--source',type=Path,required=True);p.add_argument('--class',dest='cls',choices=['salt_jar','mustard_bottle'],required=True);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R) and not out.exists();subprocess.run([sys.executable,str(R/'tools/prepare_short_grasp_fixture.py'),'--output',str(out),'--class',a.cls,'--style','top'],check=True);manifest=json.load(open(out/'manifest.json'));spec=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][a.cls];states=json.load(open(a.source/'joint_states.json'));js=states[-1]['msg'];q=dict(zip(js['name'],js['position']));center=(q['finger_left_joint']-q['finger_right_joint'])/2;q['finger_left_joint']=spec['closing_position']+center;q['finger_right_joint']=spec['closing_position']-center
robot=E.parse(out/'robot.urdf')
for j in robot.findall('ros2_control/joint'):
 if j.get('name') not in q:continue
 for interface in j.findall('command_interface')+j.findall('state_interface'):
  if interface.get('name')=='position':
   value=interface.find("param[@name='initial_value']")
   if value is None:value=E.SubElement(interface,'param',name='initial_value')
   value.text=str(q[j.get('name')])
robot.write(out/'robot.urdf',encoding='unicode',xml_declaration=True);base=np.eye(4);base[:3,3]=[4.5,-3.18,.0015];base[:3,:3]=Rotation.from_euler('z',-math.pi/2).as_matrix();relative=np.eye(4);relative[:3,3]=[0,center,spec['top_tcp_offset_m']];relative[:3,:3]=Rotation.from_euler('x',math.pi).as_matrix();pose=base@transforms(robot.getroot(),q)['ur5e_tool0']@relative;xyz=pose[:3,3].tolist();rpy=Rotation.from_matrix(pose[:3,:3]).as_euler('xyz').tolist();world=E.parse(out/'world.sdf');world.find(f"world/model[@name='{a.cls}']/pose").text=' '.join(map(str,xyz+rpy));world.write(out/'world.sdf',encoding='unicode',xml_declaration=True);nav=yaml.safe_load((out/'nav2_params.yaml').read_text());nav['amcl']['ros__parameters']['initial_pose'].update(x=4.5,y=-3.18,yaw=-math.pi/2);(out/'nav2_params.yaml').write_text(yaml.safe_dump(nav,sort_keys=False));manifest.update(mode='focused_top_placement',robot_spawn=[4.5,-3.18,.0015,0,0,-math.pi/2],initial_arm={k:v for k,v in q.items() if k.startswith('ur5e_') or k.startswith('finger_')},object_setup_world=xyz,object_setup_rpy=rpy,initialization_policy='recorded robot joints + class-calibrated relative geometry only; initial grasp preload equals validated closing target, physics must establish real contacts; no runtime pose/reset/weld',source_robot_feedback=str(a.source),gui_config='stage3_release_closeup_gui.config');(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');print(out)
