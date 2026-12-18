#!/usr/bin/env python3
"""Replay a saved camera configuration as a fresh initial condition, never live control."""
import argparse,json,math,subprocess,sys,hashlib,xml.etree.ElementTree as E
from pathlib import Path
import yaml
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R)
x=next(x for x in json.load(open(R/'docs/verification/stage4/overnight_reliability_speed/trials.json')) if x['id']=='M02_v2_h12_B');s=Path(x['session']);body=next(x for x in json.load(open(s/'poses_ground_truth.json'))[-1]['data'] if x['name']=='mobile_manipulator');q=body['orientation'];yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2));arm=json.load(open(s/'controller_states.json'))[-1]['msg'];joints=dict(zip(arm['joint_names'],arm['feedback']['positions']));joints.update(finger_left_joint=0.,finger_right_joint=0.)
subprocess.run([sys.executable,str(R/'tools/prepare_overnight_profile.py'),'--output',str(out),'--rtf','1.5'],check=True);m=json.load(open(out/'manifest.json'));m.update(robot_spawn=[body['position']['x'],body['position']['y'],.15,0,0,yaw],initial_arm=joints,observation_replay_source=str(s),ground_truth_scope='Saved pose only sets independent fresh initial condition; no runtime truth subscription/control; output perception frame base_footprint')
r=E.parse(out/'robot.urdf')
for j in r.findall('ros2_control/joint'):
 if j.get('name') not in joints:continue
 for interface in j:
  if interface.tag in ['command_interface','state_interface'] and interface.get('name')=='position':
   v=interface.find("param[@name='initial_value']")
   if v is None:v=E.SubElement(interface,'param',name='initial_value')
   v.text=str(joints[j.get('name')])
r.write(out/'robot.urdf',encoding='unicode',xml_declaration=True);params=yaml.safe_load((out/'nav2_params.yaml').read_text());params['amcl']['ros__parameters']['initial_pose'].update(x=m['robot_spawn'][0],y=m['robot_spawn'][1],yaw=yaw);(out/'nav2_params.yaml').write_text(yaml.safe_dump(params,sort_keys=False));m['performance']['robot_urdf_sha256']=hashlib.sha256((out/'robot.urdf').read_bytes()).hexdigest();(out/'manifest.json').write_text(json.dumps(m,indent=2)+'\n');print(out)
