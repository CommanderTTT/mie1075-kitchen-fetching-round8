#!/usr/bin/env python3
"""Reproducible isolated transit setup; no runtime pose controls."""
import argparse,json,subprocess,sys,xml.etree.ElementTree as E
from pathlib import Path
import yaml
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(ROOT) and not out.exists()
subprocess.run([sys.executable,str(ROOT/'tools/prepare_grasp_scene.py'),'--output',str(out),'--integration','--dx','-.08','--dy','.03'],check=True)
m=out/'manifest.json';data=json.loads(m.read_text());data['robot_spawn'][1]=3.10;data['isolated_fixture_note']='Start behind precision goal; grasp targets from wrist RGB-D, truth evaluation only'
state=E.parse(ROOT/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf').find("group_state[@name='dock_ready']");values={j.get('name'):j.get('value') for j in state};data['initial_arm']=values;m.write_text(json.dumps(data,indent=2)+'\n')
r=E.parse(out/'robot.urdf')
for j in r.findall('ros2_control/joint'):
 if j.get('name') not in values:continue
 for i in j:
  if i.tag in ['command_interface','state_interface'] and i.get('name')=='position':
   v=i.find("param[@name='initial_value']")
   if v is None:v=E.SubElement(i,'param',name='initial_value')
   v.text=values[j.get('name')]
r.write(out/'robot.urdf',encoding='unicode',xml_declaration=True)
f=out/'nav2_params.yaml';d=yaml.safe_load(f.read_text());d['amcl']['ros__parameters']['initial_pose']['y']=3.10;f.write_text(yaml.safe_dump(d,sort_keys=False))
