#!/usr/bin/env python3
"""Independent dynamic robot kitchen fixture; placements are setup/evaluation only."""
import argparse,json,subprocess
from pathlib import Path
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--integration',action='store_true');p.add_argument('--dx',type=float,default=0.);p.add_argument('--dy',type=float,default=0.);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(ROOT);assert abs(a.dx)<=.15 and abs(a.dy)<=.12;out.mkdir(parents=True,exist_ok=True)
w=E.parse(ROOT/'src/mobile_manipulator_gazebo/worlds/kitchen_stage1.sdf');world=w.getroot().find('world');obj=world.find("model[@name='workpiece']");obj.find('pose').text=f'{4.5+a.dx} {4+a.dy} 1.2 0 0 0'
# Contact sensor adds measurement only; collision, mass/inertia, friction unchanged.
link=obj.find('link');collision=link.find('collision').get('name')
s=E.SubElement(link,'sensor',name='stage3_contact',type='contact');E.SubElement(s,'always_on').text='true';E.SubElement(s,'update_rate').text='50';E.SubElement(s,'topic').text='/stage3/object_contacts';E.SubElement(E.SubElement(s,'contact'),'collision').text=collision
if not any('contact-system' in x.get('filename','') for x in world.findall('plugin')):E.SubElement(world,'plugin',filename='gz-sim-contact-system',name='gz::sim::systems::Contact')
w.write(out/'world.sdf',encoding='unicode',xml_declaration=True)
r=E.fromstring(subprocess.check_output(['xacro',str(ROOT/'src/mobile_manipulator_description/urdf/mobile_manipulator.gazebo.xacro')]))
srdf=E.parse(ROOT/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');state=srdf.find("group_state[@name='stowed']" if a.integration else "group_state[@name='dock_ready']");q={j.get('name'):j.get('value') for j in state.findall('joint')}
for j in r.findall("ros2_control/joint"):
 if j.get('name') not in q:continue
 for tag in ['command_interface','state_interface']:
  interface=j.find(f"{tag}[@name='position']")
  if interface is None:continue
  value=interface.find("param[@name='initial_value']")
  if value is None:value=E.SubElement(interface,'param',name='initial_value')
  value.text=q[j.get('name')]
E.ElementTree(r).write(out/'robot.urdf',encoding='unicode',xml_declaration=True)
(out/'manifest.json').write_text(json.dumps({'object_setup_world':[4.5+a.dx,4+a.dy,1.2],'dx':a.dx,'dy':a.dy,'robot_spawn':[4.5,2.5 if a.integration else 3.18,.15,0,0,1.5707963267948966],'initial_arm':q,'contact_sensor_collision':collision,'target_runtime_source':'wrist RGB-D only','truth_use':'evaluation only'},indent=2));print(out)

if a.integration:
 import yaml
 params=yaml.safe_load((ROOT/'src/mobile_manipulator_nav/config/nav2_params.yaml').read_text())
 params['amcl']['ros__parameters']['initial_pose'].update(x=4.5,y=2.5,yaw=1.5707963267948966)
 for which in ['local_costmap','global_costmap']:params[which][which]['ros__parameters']['footprint']='[ [0.505, 0.36], [0.505, -0.36], [-0.505, -0.36], [-0.505, 0.36] ]'
 (out/'nav2_params.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
