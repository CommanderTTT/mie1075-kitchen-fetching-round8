#!/usr/bin/env python3
"""Three-object fixtures; runtime perception never reads scenario object poses."""
import argparse,json,subprocess,sys,math,xml.etree.ElementTree as E,hashlib
from pathlib import Path
import yaml
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--target',choices=['mustard_bottle','salt_jar','tea_box'],required=True);p.add_argument('--arrangement',choices=['A','B','T0','V0','absent','ambiguous'],default='A');p.add_argument('--mode',choices=['mission','observation','pick','transport'],default='mission');p.add_argument('--short-nav',action='store_true');p.add_argument('--method',choices=['auto','baseline','staged_yolo_classical'],default='auto');a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R) and not out.exists();base_arr=a.arrangement if a.arrangement in ['A','B'] else 'A'
cmd=[sys.executable,str(R/'tools/prepare_loaded_full_fixture_v2.py'),'--output',str(out),'--class',a.target,'--arrangement',base_arr]
if a.target=='salt_jar':cmd+=['--goal-pitch',str(math.radians(3)),'--goal-y','-3.82']
subprocess.run(cmd,check=True);m=json.load(open(out/'manifest.json'));m.update(three_object_cohort=True,scenario_partition='final_test' if a.arrangement in ['A','B'] else ('development' if a.arrangement=='T0' else 'validation'),arrangement=a.arrangement,mode='three_object_'+a.mode,grasp_height_offset=.04 if a.target=='tea_box' else .025,initial_pose_documentation='KITCHEN.md preserved anchor; kitchen_bringup.launch.py x=-4,y=0,z=.15; base launch yaw0',formal_initial_pose=[-4.,0.,.15,0.,0.,0.],container_contact_audit=False)
if a.target=='tea_box':m['release_object_pose']=[4.5,-3.83,.455,math.radians(170)];m.update(method='baseline',weights='',python_prefix='',perception_route_description='classical green silhouette plus observed wide cuboid face/edges, calibrated RGB-D and observed support; not YOLO')
selected=('baseline' if a.target in ['mustard_bottle','tea_box'] else 'staged_yolo_classical') if a.method=='auto' else a.method
assert not(a.target=='tea_box' and selected!='baseline'),'Old2class weights do not recognize Tea'
m['mission_tree']='kitchen_objects_three_full.xml';m['method']=selected;m['route_selection_policy']='explicit launch-time choice, no automatic runtime fallback; mustard classical in3object scene because frozen2classYOLO produced an extra raw candidate, strict ambiguity gate retained'
if selected=='baseline':
 m.update(weights='',python_prefix='');m['preserved_unused_model_sha256']=m.pop('weights_sha256',None);m['perception_route_description']='explicit class-specific color/shape and RGB-D geometry; Tea uses observed cuboid face/edges, bottle uses known-radius body and support; not pure YOLO'

world=E.parse(out/'world.sdf')
if a.arrangement not in ['A','B']:
 coords={'T0':{'mustard_bottle':(4.32,4.08),'salt_jar':(4.68,4.08),'tea_box':(4.5,3.98)},'V0':{'mustard_bottle':(4.35,4.08),'salt_jar':(4.65,4.08),'tea_box':(4.49,3.99)}}.get(a.arrangement,{'mustard_bottle':(4.34,4.),'salt_jar':(4.50,4.),'tea_box':(4.66,4.)})
 for o in m['objects']:
  model=world.find(f"world/model[@name='{o['class']}']");x,y=coords[o['class']];o['initial_origin_world'][:2]=[x,y];model.find('pose').text=' '.join(map(str,o['initial_origin_world']+[0,0,0]))
 if a.arrangement=='absent':world.find('world').remove(world.find(f"world/model[@name='{a.target}']"));m['objects']=[o for o in m['objects'] if o['class']!=a.target]
 if a.arrangement=='ambiguous':
  import copy
  model=copy.deepcopy(world.find(f"world/model[@name='{a.target}']"));model.set('name',a.target+'_duplicate');model.find('pose').text=f'4.47 3.90 {next(o for o in m["objects"] if o["class"]==a.target)["initial_origin_world"][2]} 0 0 0';world.find('world').append(model)
world.write(out/'world.sdf',encoding='unicode',xml_declaration=True)
robot=E.parse(out/'robot.urdf')
if a.mode=='mission':base=[-4.,0.,.15,0.,0.,0.]
else:
 base=[4.5,3.18,.15,0,0,math.pi/2];q=dict(zip(['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']],[-2.331879,-2.865288,1.990366,3.3165143071795864,.611082,1.570796]));m.update(initial_arm=q,initial_wrist1_expected=q['ur5e_wrist_1_joint'],wrist1_turns_before_grasp=1)
 for j in robot.findall('ros2_control/joint'):
  if j.get('name') not in q:continue
  for interface in j.findall('command_interface')+j.findall('state_interface'):
   if interface.get('name')=='position':
    z=interface.find("param[@name='initial_value']")
    if z is None:z=E.SubElement(interface,'param',name='initial_value')
    z.text=str(q[j.get('name')])
 if a.mode=='transport':m['test_tree']='kitchen_objects_loaded_clearance.xml' if a.short_nav else 'kitchen_objects_loaded_transport.xml';m['short_navigation_test']=a.short_nav
robot.write(out/'robot.urdf',encoding='unicode',xml_declaration=True);m['robot_spawn']=base;nav=yaml.safe_load((out/'nav2_params.yaml').read_text());nav['amcl']['ros__parameters']['initial_pose'].update(x=base[0],y=base[1],yaw=base[5]);(out/'nav2_params.yaml').write_text(yaml.safe_dump(nav,sort_keys=False));m['registry_sha256']=hashlib.sha256((R/'src/perception_stage2/perception_stage2/kitchen_objects.json').read_bytes()).hexdigest();m['reset_policy']='fresh server/domain/partition; no state load or object reset after goal';m['formal_acceptance_eligible']=a.mode=='mission' and a.arrangement in ['A','B'];(out/'manifest.json').write_text(json.dumps(m,indent=2)+'\n');subprocess.run([sys.executable,str(R/'tools/add_container_contact_audit_v2.py'),'--fixture',str(out)],check=True);print(out)
