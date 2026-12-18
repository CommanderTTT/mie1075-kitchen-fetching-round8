#!/usr/bin/env python3
"""Fresh near-pickup initial scenario; no runtime reset/teleport."""
import argparse,json,subprocess,sys,hashlib,xml.etree.ElementTree as E
from pathlib import Path
import yaml
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);p.add_argument('--profile',choices=['original','v2','v3'],default='v2');p.add_argument('--object',choices=['A','B'],default='B');p.add_argument('--rtf',type=float,choices=[1.,1.5,2.]);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R)
cmd=[sys.executable,str(R/('tools/prepare_overnight_profile.py' if a.profile in ['v2','v3'] else 'tools/prepare_stage4_performance.py')),'--output',str(out),'--rtf',str(a.rtf if a.rtf is not None else (1.5 if a.profile in ['v2','v3'] else 1.))]
if a.profile=='original':cmd+=['--profile','original']
if a.profile=='v3':cmd+=['--clock-hz','200']
subprocess.run(cmd,check=True);m=json.load(open(out/'manifest.json'));m['robot_spawn'][1]=3.10;srdf=E.parse(R/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');q={x.get('name'):x.get('value') for x in srdf.find("group_state[@name='stowed']")};m.update(initial_arm=q,near_pick=True,scenario_object=a.object)
r=E.parse(out/'robot.urdf')
for j in r.findall('ros2_control/joint'):
 if j.get('name') in q:
  for interface in j:
   if interface.tag in ['command_interface','state_interface'] and interface.get('name')=='position':
    v=interface.find("param[@name='initial_value']")
    if v is None:v=E.SubElement(interface,'param',name='initial_value')
    v.text=q[j.get('name')]
r.write(out/'robot.urdf',encoding='unicode',xml_declaration=True)
params=yaml.safe_load((out/'nav2_params.yaml').read_text());params['amcl']['ros__parameters']['initial_pose']['y']=3.10;(out/'nav2_params.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
if a.object=='A':
 w=E.parse(out/'world.sdf');w.find("world/model[@name='workpiece']/pose").text='4.42 4.03 1.2 0 0 0';w.write(out/'world.sdf',encoding='unicode',xml_declaration=True);m.update(dx=-.08,dy=.03,object_setup_world=[4.42,4.03,1.2])
m['performance']['robot_urdf_sha256']=hashlib.sha256((out/'robot.urdf').read_bytes()).hexdigest()
(out/'manifest.json').write_text(json.dumps(m,indent=2)+'\n')
