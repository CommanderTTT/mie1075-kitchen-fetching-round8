#!/usr/bin/env python3
"""Freeze new independent arrangement splits before capture; no legacy data touched."""
import json,subprocess,sys,math,hashlib,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];root=R/'log/kitchen_objects_quintic_20261027/data_scenes_v5';root.mkdir(exist_ok=True);config=R/'config/kitchen_objects_dataset_v5.json';assert not config.exists();rng=np.random.default_rng(10752771);scenes=[]
for group,split,arrangement in [(140,'train','A'),(141,'train','B'),(142,'train','A'),(143,'train','absent'),(240,'val','B'),(340,'test','B'),(341,'test','absent'),(342,'test','ambiguous')]:
 folder=root/str(group);subprocess.run([sys.executable,str(R/'tools/prepare_kitchen_objects.py'),'--output',str(folder),'--target-class','mustard_bottle','--arrangement',arrangement,'--near-pickup','--observation'],check=True,stdout=subprocess.DEVNULL);m=json.load(open(folder/'manifest.json'));robot=E.parse(folder/'robot.urdf');q={k:float(v) for k,v in m['initial_arm'].items()};q.update(dict(zip(['ur5e_shoulder_pan_joint','ur5e_shoulder_lift_joint','ur5e_elbow_joint','ur5e_wrist_1_joint','ur5e_wrist_2_joint','ur5e_wrist_3_joint'],[-2.341879,-2.865288,1.990366,-2.966671,.611082,1.570796])));assert all(k.startswith('ur5e_') for k in q);q.update(finger_left_joint=.04,finger_right_joint=.04)
 for j in robot.findall('joint'):
  if j.get('type')=='fixed':continue
  o=j.find('origin')
  if o is None:o=E.SubElement(j,'origin',xyz='0 0 0',rpy='0 0 0')
  mat=Rotation.from_euler('xyz',list(map(float,o.get('rpy','0 0 0').split()))).as_matrix();axis=j.find('axis');axis=np.array(list(map(float,axis.get('xyz','1 0 0').split()))) if axis is not None else np.array([1.,0,0]);v=q.get(j.get('name'),0.)
  if j.get('type') in ['revolute','continuous']:o.set('rpy',' '.join(map(str,Rotation.from_matrix(mat@Rotation.from_rotvec(axis*v).as_matrix()).as_euler('xyz'))))
  else:o.set('xyz',' '.join(map(str,np.array(list(map(float,o.get('xyz','0 0 0').split())))+mat@axis*v)))
  j.set('type','fixed')
  for child in list(j):
   if child.tag not in ['origin','parent','child']:j.remove(child)
 for c in robot.findall('ros2_control'):robot.getroot().remove(c)
 for g in robot.findall('gazebo'):
  for plugin in g.findall('plugin'):g.remove(plugin)
 E.SubElement(E.SubElement(robot.getroot(),'gazebo'),'static').text='true';robot.write(folder/'robot.urdf',encoding='unicode',xml_declaration=True)
 world=E.parse(folder/'world.sdf');w=world.getroot().find('world');offsetx=float(rng.uniform(-.025,.025));offsety=.14+float(rng.uniform(-.025,.025))
 for obj in m['objects']:
  pos=obj['initial_origin_world'];pos[0]+=offsetx;pos[1]+=offsety;yaw=float(rng.uniform(-math.pi,math.pi));w.find(f"model[@name='{obj['entity']}']/pose").text=' '.join(map(str,pos+[0,0,yaw]));obj.update(name=obj['entity'],class_id=0 if obj['class']=='mustard_bottle' else 1,dimensions=[obj['radius'],obj['height']],yaw=yaw)
 # Independent held-out groups and illumination, not augmented consecutive
 # frames mixed across splits. Camera posture family is deliberately shared.
 light=w.find('light');level=float(rng.uniform(.72,1.0))
 if light is not None:light.find('diffuse').text=f'{level} {level} {level} 1'
 world.write(folder/'world.sdf',encoding='unicode',xml_declaration=True);spawn=[4.5,3.18,.0015,math.pi/2];views=[[spawn[0]+dx,spawn[1]+dy,spawn[2],spawn[3]+yaw] for dx,dy,yaw in [(-.08,-.04,-.08),(-.04,-.02,-.04),(0,0,0),(.04,-.02,.04),(.08,-.04,.08),(-.05,.02,-.02),(0,.04,.02),(.23,.02,.22)]]
 m.update(arrangement=group,layout_kind=arrangement,split=split,family='validated_active_view58_static_fixture',joint_values=q,views=views,observation_spawn=spawn[:3],observation_yaw=spawn[3],lighting_diffuse=level,ground_truth_policy='initialization/labels/evaluation only; no pose supplied to inference',scenario_preparation_only=True);m['configuration_sha256']=hashlib.sha256(json.dumps(m,sort_keys=True).encode()).hexdigest();(folder/'manifest.json').write_text(json.dumps(m,indent=2)+'\n');scenes.append({'group':group,'split':split,'scene':str(folder.relative_to(R)),'layout_kind':arrangement,'configuration_sha256':m['configuration_sha256']})
config.write_text(json.dumps({'seed':10752771,'scenes':scenes,'status':'locked_before_collection_and_training','frames_per_scene':8,'classes':{'0':'mustard_bottle','1':'salt_jar'},'legacy_datasets_used':False,'split_policy':'scene arrangement split before augmentation; all views of one arrangement stay in same split'},indent=2)+'\n');print(config)
