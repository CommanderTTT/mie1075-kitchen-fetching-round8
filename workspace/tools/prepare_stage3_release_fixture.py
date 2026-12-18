#!/usr/bin/env python3
"""Static initial setup: supported cylinder, open fingers; no teleport/weld at runtime."""
import argparse,json,subprocess,xml.etree.ElementTree as E
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(ROOT);out.mkdir(parents=True,exist_ok=False)
data=json.loads((ROOT/'tools/data/stage3_release_fixture.json').read_text());q=data['joints']
r=E.fromstring(subprocess.check_output(['xacro',str(ROOT/'src/mobile_manipulator_description/urdf/mobile_manipulator.gazebo.xacro')]))
for j in r.findall('ros2_control/joint'):
 if j.get('name') not in q:continue
 for interface in j:
  if interface.tag not in ['command_interface','state_interface'] or interface.get('name')!='position':continue
  v=interface.find("param[@name='initial_value']")
  if v is None:v=E.SubElement(interface,'param',name='initial_value')
  v.text=str(q[j.get('name')])
E.ElementTree(r).write(out/'robot.urdf',encoding='unicode',xml_declaration=True)
w=E.parse(ROOT/'src/mobile_manipulator_gazebo/worlds/kitchen_stage1.sdf');world=w.find('world');obj=world.find("model[@name='workpiece']");obj.find('pose').text=' '.join(map(str,[*data['object_setup_world'],0,0,0]));link=obj.find('link');s=E.SubElement(link,'sensor',name='stage3_contact',type='contact');E.SubElement(s,'always_on').text='true';E.SubElement(s,'update_rate').text='50';E.SubElement(s,'topic').text='/stage3/object_contacts';E.SubElement(E.SubElement(s,'contact'),'collision').text=link.find('collision').get('name')
if not any('contact-system' in x.get('filename','') for x in world.findall('plugin')):E.SubElement(world,'plugin',filename='gz-sim-contact-system',name='gz::sim::systems::Contact')
w.write(out/'world.sdf',encoding='unicode',xml_declaration=True);data.update(dx=0,dy=0,mode='focused container close/lift/release/retreat, not a full mission');(out/'manifest.json').write_text(json.dumps(data,indent=2)+'\n');print(out)
