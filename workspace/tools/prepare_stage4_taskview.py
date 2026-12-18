#!/usr/bin/env python3
"""Prepare frozen observation fixtures only; original robot/world remain untouched."""
import json,subprocess,math,hashlib,argparse
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--independent-roi-test',action='store_true');a=p.parse_args();root=R/('log/stage4/roi_geometry_20261026' if a.independent_roi_test else 'log/stage4/taskview_yolo_20261026');root.mkdir(exist_ok=True)
poses=json.loads((R/'config/stage4/taskview_observation_poses.json').read_text())['poses']
configs=[];rng=np.random.default_rng(107527 if a.independent_roi_test else 107526)
for split,ids in ([('test',range(400,404))] if a.independent_roi_test else [('train',range(100,112)),('val',range(200,204)),('test',range(300,306))]):
 for idx,group in enumerate(ids):
  folder=root/f'scene_{group}';assert not folder.exists(),folder
  subprocess.run(['python3',str(R/'tools/prepare_perception_scene.py'),'--output',str(folder),'--arrangement',str(group)],check=True,stdout=subprocess.DEVNULL)
  family=['dock_ready','grasp_ready','approach'][idx%3];q=poses[family].copy();q.update(finger_left_joint=.04 if family!='dock_ready' else 0.,finger_right_joint=.04 if family!='dock_ready' else 0.)
  robot=E.fromstring(subprocess.check_output(['xacro',str(R/'src/mobile_manipulator_description/urdf/mobile_manipulator.gazebo.xacro')]))
  for j in robot.findall('joint'):
   if j.get('type')=='fixed':continue
   val=q.get(j.get('name'),0.);o=j.find('origin')
   if o is None:o=E.SubElement(j,'origin',xyz='0 0 0',rpy='0 0 0')
   mat=Rotation.from_euler('xyz',list(map(float,o.get('rpy','0 0 0').split()))).as_matrix();axis=j.find('axis');axis=np.array(list(map(float,axis.get('xyz','1 0 0').split()))) if axis is not None else np.array([1.,0,0])
   if j.get('type') in ['revolute','continuous']:o.set('rpy',' '.join(map(str,Rotation.from_matrix(mat@Rotation.from_rotvec(axis*val).as_matrix()).as_euler('xyz'))))
   else:o.set('xyz',' '.join(map(str,np.array(list(map(float,o.get('xyz','0 0 0').split())))+mat@axis*val)))
   j.set('type','fixed')
   for child in list(j):
    if child.tag not in ['origin','parent','child']:j.remove(child)
  for c in robot.findall('ros2_control'):robot.remove(c)
  for gz in robot.findall('gazebo'):
   for plugin in gz.findall('plugin'):gz.remove(plugin)
  E.SubElement(E.SubElement(robot,'gazebo'),'static').text='true';E.ElementTree(robot).write(folder/'robot.urdf',encoding='unicode',xml_declaration=True)
  world=E.parse(folder/'world.sdf');w=world.getroot().find('world');target=w.find("model[@name='workpiece']");yellow=[4.5+float(rng.uniform(-.065,.045)),4.+float(rng.uniform(-.045,.045)),.8];absent=idx in ([5,11] if split=='train' else [3] if split=='val' else ([3] if a.independent_roi_test else [4]));yaw=float(rng.uniform(-.65,.65))
  if absent:w.remove(target)
  else:target.find('pose').text=f'{yellow[0]} {yellow[1]} 1.2 0 0 {yaw}'
  objects=[] if absent else [{'name':'workpiece','class':'yellow_cylinder','dimensions':[.03,.4]}]
  for name,pos,dims in [('blue_box',[4.70-float(rng.uniform(0,.035)),3.88+float(rng.uniform(0,.055)),.67],[.1,.1,.14]),('green_cylinder',[4.29+float(rng.uniform(-.02,.02)),4.10+float(rng.uniform(-.05,.05)),.70],[.035,.2])]:
   m=w.find(f"model[@name='{name}']");m.find('pose').text=' '.join(map(str,pos+[0,0,float(rng.uniform(-1,1))]));objects.append({'name':name,'class':name,'dimensions':dims})
  # Same-colour wrong-height puck remains a deliberately unlabeled distractor.
  light=w.find('light');level=float(rng.uniform(.68,1.))
  if light is not None:
   light.find('diffuse').text=f'{level} {level} {level} 1';direction=light.find('direction')
   if direction is not None:direction.text=f'{rng.uniform(-.6,.6)} {rng.uniform(-.5,.5)} -1'
  world.write(folder/'world.sdf',encoding='unicode',xml_declaration=True)
  # Actual settled base height, not the original dynamic spawn/drop height.
  spawn=[4.5+float(rng.uniform(-.035,.035)),3.18+float(rng.uniform(-.025,.025)),.0015,math.pi/2+float(rng.uniform(-.02,.02))]
  views=[[spawn[0]+dx,spawn[1]+dy,spawn[2],spawn[3]+da] for dx,dy,da in [(-.025,-.035,-.02),(0,-.035,0),(.025,-.035,.02),(-.025,0,.01),(0,0,0),(.025,0,-.01),(-.015,.025,-.015),(.015,.025,.015)]]
  manifest={'scene_revision':'taskview_v1','arrangement':group,'split':split,'family':family,'joint_values':q,'observation_spawn':spawn[:3],'observation_yaw':spawn[3],'views':views,'objects':objects,'yellow_absent':absent,'yellow_nominal':yellow,'lighting_diffuse':level,'ground_truth_policy':'labels/evaluation only; no simulator pose input to detector/localizer','sensor':'unchanged wrist RGB-D; robot frozen at measured/named pose; no controllers, navigation, MoveIt or missions','preparation_policy':'Gz set_pose changes static observation fixture between images, never evaluated as robot motion','split_policy':'independent capture/layout IDs and randomized arrangements; posture categories shared/stratified, not a novel-camera-family test'}
  manifest['configuration_sha256']=hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest();(folder/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');configs.append({'group':group,'split':split,'scene':str(folder.relative_to(R)),'family':family,'configuration_sha256':manifest['configuration_sha256']})
(R/('config/stage4/roi_test_20261026.json' if a.independent_roi_test else 'config/stage4/taskview_collection_20261026.json')).write_text(json.dumps({'seed':107527 if a.independent_roi_test else 107526,'scenes':configs,'status':'locked_before_collection_and_training','legacy_test_excluded':True,'frames_per_group':8},indent=2)+'\n');print('Prepared',len(configs),'independent scene groups')
