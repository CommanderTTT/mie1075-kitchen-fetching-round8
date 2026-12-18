#!/usr/bin/env python3
"""Prepare separate dynamic observation fixtures; preserves kitchen and physics."""
import subprocess,json,xml.etree.ElementTree as E,hashlib,math
from pathlib import Path
R=Path(__file__).resolve().parents[1];root=R/'log/stage4/active_vision_20261026';q=json.load(open(R/'config/stage4/taskview_observation_poses.json'))['poses']['dock_ready'].copy();q.update(finger_left_joint=.04,finger_right_joint=.04)
scenarios=[{'id':500,'split':'development','yellow':[4.50,4.,.8],'blue':[4.69,3.91,.67],'yaw':.2,'light':.85}, {'id':510,'split':'test','yellow':[4.475,4.025,.8],'blue':[4.67,3.935,.67],'yaw':-.34,'light':.72}, {'id':511,'split':'test','yellow':[4.525,3.985,.8],'blue':[4.715,3.895,.67],'yaw':.67,'light':1.}]
for a in scenarios:
 folder=root/f'scene_{a["id"]}';assert not folder.exists();subprocess.run(['python3',str(R/'tools/prepare_perception_scene.py'),'--output',str(folder),'--arrangement',str(a['id'])],check=True,stdout=subprocess.DEVNULL)
 world=E.parse(folder/'world.sdf');w=world.getroot().find('world');w.find("model[@name='workpiece']/pose").text=f'{a["yellow"][0]} {a["yellow"][1]} 1.2 0 0 0';w.find("model[@name='blue_box']/pose").text=' '.join(map(str,a['blue']+[0,0,a['yaw']]));w.find("model[@name='green_cylinder']/pose").text='4.29 4.10 .70 0 0 .3';w.find('light/diffuse').text=' '.join([str(a['light'])]*3+['1']);world.write(folder/'world.sdf',encoding='unicode',xml_declaration=True)
 robot=E.fromstring(subprocess.check_output(['xacro',str(R/'src/mobile_manipulator_description/urdf/mobile_manipulator.gazebo.xacro')]))
 for j in robot.findall('ros2_control/joint'):
  if j.get('name') not in q:continue
  for tag in ['command_interface','state_interface']:
   interface=j.find(f"{tag}[@name='position']")
   if interface is None:continue
   value=interface.find("param[@name='initial_value']")
   if value is None:value=E.SubElement(interface,'param',name='initial_value')
   value.text=str(q[j.get('name')])
 E.ElementTree(robot).write(folder/'robot.urdf',encoding='unicode',xml_declaration=True)
 collision=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))
 for name,c,size in [('yellow_observation_keepout',[4.5,4.,.8],[.18,.18,.41]),('blue_observation_keepout',[4.69,3.91,.67],[.20,.20,.15]),('green_observation_keepout',[4.29,4.10,.70],[.17,.20,.21])]:collision['boxes'].append({'id':name,'center':c,'size':size})
 (folder/'collision_scene.json').write_text(json.dumps(collision,indent=2)+'\n')
 a.update(robot_spawn=[4.5,3.18,.15,0,0,math.pi/2],joint_values=q,objects=[{'name':'workpiece','class':'yellow_cylinder','dimensions':[.03,.4]},{'name':'blue_box','class':'blue_box','dimensions':[.1,.1,.14]},{'name':'green_cylinder','class':'green_cylinder','dimensions':[.035,.2]}],sensor='unchanged real dynamic wrist RGB-D',target_runtime_source='RGB-D only; fixture coordinates labels/evaluation only',observation_only=True)
 (folder/'manifest.json').write_text(json.dumps(a,indent=2)+'\n')
(R/'config/stage4/active_vision_scenarios_20261026.json').write_text(json.dumps({'seed':107528,'scenarios':scenarios,'split_policy':'500 development;510,511 final heldout; never train on final; fixed before trials'},indent=2)+'\n');print('Prepared',len(scenarios))
