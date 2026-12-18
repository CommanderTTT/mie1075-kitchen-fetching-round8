#!/usr/bin/env python3
"""Opt-in two-object fixture, independent of preserved kitchen/default entrypoint."""
import argparse,json,sys,subprocess,xml.etree.ElementTree as E,hashlib
from pathlib import Path
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.kitchen_registry import OBJECTS,REGISTRY
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--target-class',choices=list(OBJECTS),required=True);p.add_argument('--arrangement',choices=['A','B','absent','ambiguous'],default='A');p.add_argument('--near-pickup',action='store_true');p.add_argument('--observation',action='store_true');p.add_argument('--active-observation',action='store_true');a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R) and not out.exists()
subprocess.run([sys.executable,str(R/'tools/prepare_overnight_profile.py'),'--output',str(out),'--rtf','1.5'],check=True);w=E.parse(out/'world.sdf');world=w.getroot().find('world');world.remove(world.find("model[@name='workpiece']"));objects=[]
for i,name in enumerate(OBJECTS):
 if a.arrangement=='absent' and name==a.target_class:continue
 spec=OBJECTS[name];m=E.parse(R/'src/mobile_manipulator_gazebo/models/kitchen_objects'/(name+'.sdf')).getroot().find('model');positions=([4.34,4.50,4.66] if a.arrangement!='B' else [4.66,4.34,4.50]);x=positions[i];position=[x,4.00,REGISTRY['support_z_m']+spec['height']/2+.002];E.SubElement(m,'pose').text=' '.join(map(str,position+[0,0,0]))
 for uri in list(m.iter('uri'))+list(m.iter('albedo_map')):uri.text='file://'+str(R/'src/mobile_manipulator_gazebo/models/kitchen_objects'/Path(uri.text).name)
 link=m.find('link');sensor=E.SubElement(link,'sensor',name='stage3_contact',type='contact');E.SubElement(sensor,'always_on').text='true';E.SubElement(sensor,'update_rate').text='50';E.SubElement(sensor,'topic').text='/kitchen_objects/'+name+'/contacts';contact=E.SubElement(sensor,'contact')
 for collision in link.findall('collision'):E.SubElement(contact,'collision').text=collision.get('name')
 world.append(m);objects.append({'class':name,'entity':name,'initial_origin_world':position,'height':spec['height'],'radius':spec['radius']})
 if a.arrangement=='ambiguous' and name==a.target_class:
  import copy
  twin=copy.deepcopy(m);twin.set('name',name+'_duplicate');twin.find('pose').text=f'{x} 4.10 {position[2]} 0 0 0';world.append(twin);objects.append({'class':name,'entity':name+'_duplicate','initial_origin_world':[x,4.10,position[2]],'height':spec['height'],'radius':spec['radius']})
w.write(out/'world.sdf',encoding='unicode',xml_declaration=True);mf=json.load(open(out/'manifest.json'));mf.update(target_class=a.target_class,objects=objects,arrangement=a.arrangement,method='baseline',weights='',selected_entity=a.target_class,runtime_pose_source='actual requested-class wrist RGB-D, no model coordinates',support_plane_world=REGISTRY['support_z_m'],release_origin_world_z=REGISTRY['container_floor_z_m']+OBJECTS[a.target_class]['height']/2,initial_setup_only=True)
if a.near_pickup:
 import yaml
 mf['robot_spawn']=[4.5,3.18,.15,0,0,1.5707963267948966];nav=yaml.safe_load((out/'nav2_params.yaml').read_text());nav['amcl']['ros__parameters']['initial_pose'].update(x=4.5,y=3.18,yaw=1.5707963267948966);(out/'nav2_params.yaml').write_text(yaml.safe_dump(nav,sort_keys=False))
for obj in objects:
 assert 4.2+obj['radius']<obj['initial_origin_world'][0]<4.8-obj['radius'] and 3.75+obj['radius']<obj['initial_origin_world'][1]<4.25-obj['radius']
if a.observation or a.active_observation:
 robot=E.parse(out/'robot.urdf');srdf=E.parse(R/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');q={j.get('name'):j.get('value') for j in srdf.find("group_state[@name='dock_ready']")}
 if a.active_observation:q.update(dict(zip(['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']],map(str,[-2.331879,-2.865288,1.990366,-2.966671,.611082,1.570796]))))
 for joint in robot.findall('ros2_control/joint'):
  if joint.get('name') not in q:continue
  for interface in joint.findall('command_interface')+joint.findall('state_interface'):
   if interface.get('name')=='position':
    value=interface.find("param[@name='initial_value']")
    if value is None:value=E.SubElement(interface,'param',name='initial_value')
    value.text=q[joint.get('name')]
 robot.write(out/'robot.urdf',encoding='unicode',xml_declaration=True);mf['initial_arm']=q;mf['observation_setup_only']=True
mf['registry_sha256']=hashlib.sha256((R/'src/perception_stage2/perception_stage2/kitchen_objects.json').read_bytes()).hexdigest();mf['performance']['analytic_scan_jacobian']=True;(out/'manifest.json').write_text(json.dumps(mf,indent=2)+'\n');print(out)
