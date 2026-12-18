#!/usr/bin/env python3
"""Recorded MoveIt/TF/controller/held-object consistency, evaluation only."""
import argparse,json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from analyze_stage3_placement import fk
from analyze_grasp_stage3 import entity_name
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--robot',type=Path);a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
def load(n):return json.loads((a.session/(n+'.json')).read_text())
def matrix(p):
 t=np.eye(4);q=p['orientation'];t[:3,:3]=Rotation.from_quat([q[k] for k in ['x','y','z','w']]).as_matrix();t[:3,3]=[p['position'][k] for k in ['x','y','z']];return t
tfs=load('tf_snapshots');controllers=load('controller_states');poses=load('poses_ground_truth');robot_path=a.robot or a.session/'robot.urdf';assert robot_path.resolve().is_relative_to(ROOT);robot=E.parse(robot_path).getroot();rows=[]
for f in sorted(a.session.glob('planning_scene_*.json')):
 r=json.loads(f.read_text());s=r['response']['scene'];wall=r['wall'];js=s['robot_state']['joint_state'];q=dict(zip(js['name'],js['position']));controller=min(controllers,key=lambda x:abs(x['wall']-wall));msg=controller['msg'];errors=[abs(q[n]-v) for n,v in zip(msg['joint_names'],msg['feedback']['positions'])];tf=min(tfs,key=lambda x:abs(x['wall']-wall))['transforms']['map<-base_footprint']['transform'];mb=matrix({'position':tf['translation'],'orientation':tf['rotation']});box=[b for b in s['world']['collision_objects'] if b['id']=='place_table__north_wall_col'][0];actual=(matrix(box['pose'])@matrix(box['primitive_poses'][0]))[:3,3];expected=(np.linalg.inv(mb)@np.array([4.5,-3.76,.49,1]))[:3];rows.append({'file':f.name,'sim':r['sim'],'joint_state_header':js['header'],'max_arm_joint_difference_from_nearest_controller_sample_rad':max(errors),'controller_wall_delta_s':abs(controller['wall']-wall),'north_wall_transform_error_m':float(np.linalg.norm(actual-expected)),'attached_payload_count':len(s['robot_state']['attached_collision_objects']),'released_payload_in_world':any(b['id']=='target_payload' for b in s['world']['collision_objects'])})
# Inspect actual held geometry near the checked high waypoint, before release.
held=[]
for packet in load('contacts'):
 pairs=[entity_name(c.get('collision1'))+' '+entity_name(c.get('collision2')) for c in packet.get('data',{}).get('contact',[]) if c.get('position')]
 if any('finger_left' in x and 'workpiece' in x for x in pairs) and any('finger_right' in x and 'workpiece' in x for x in pairs):held.append(packet['wall'])
feedback=load('feedback');detach_start=min([x['wall'] for x in feedback if x['msg'].get('current_step')=='DETACH_PAYLOAD']+[float('inf')]);high=[]
for row in controllers:
 if row['wall']>=detach_start or not held or min(abs(x-row['wall']) for x in held)>.15:continue
 msg=row['msg'];q=dict(zip(msg['joint_names'],msg['feedback']['positions']));tb=fk(robot,q);entities={v['name']:v for v in min(poses,key=lambda x:abs(x['wall']-row['wall']))['data']};wb=matrix(entities['mobile_manipulator']);wt=wb@tb
 if np.linalg.norm(wt[:2,3]-[4.5,-4])>.04 or not .84<wt[2,3]<.86:continue
 obj=entities['workpiece'];local=np.linalg.inv(wt)@np.array([obj['position'][k] for k in ['x','y','z']]+[1]);high.append({'wall':row['wall'],'actual_object_center_tool_evaluation_only':local[:3].tolist(),'tool_world':wt[:3,3].tolist()})
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps({'scene_snapshots':rows,'high_waypoint_actual_payload_samples':high,'timestamp_note':'GetPlanningScene object and joint message headers may be zero; compare values to timestamped external observations, not pretend native scene timestamps exist.','truth_usage':'offline evaluation only'},indent=2)+'\n');print(a.output)
