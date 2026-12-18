#!/usr/bin/env python3
"""Measure held-cylinder pose relative to real controller FK; evaluation only."""
import argparse,json,math
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
from scipy.spatial.transform import Rotation
from analyze_stage3_placement import fk
ROOT=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
def load(name):return json.loads((a.session/(name+'.json')).read_text())
def matrix(p):
 t=np.eye(4);t[:3,3]=[p['position'][k] for k in ['x','y','z']];t[:3,:3]=Rotation.from_quat([p['orientation'][k] for k in ['x','y','z','w']]).as_matrix();return t
feedback=load('feedback');starts=[x['wall'] for x in feedback if x['msg'].get('current_step')=='RETREAT'];end=min([x['wall'] for x in feedback if x['msg'].get('current_step')=='NAVIGATE_TO_PLACE']+[float('inf')]);start=min(starts) if starts else end;robot=E.parse(a.session/'robot.urdf').getroot();poses=load('poses_ground_truth');gripper=load('gripper_states');rows=[]
for item in load('controller_states'):
 if not start+2<item['wall']<end:continue
 joints=dict(zip(item['msg']['joint_names'],item['msg']['feedback']['positions']));world={x['name']:x for x in min(poses,key=lambda x:abs(x['wall']-item['wall']))['data']};tool=matrix(world['mobile_manipulator'])@fk(robot,joints);obj=matrix(world['workpiece']);local=np.linalg.inv(tool)@obj;f=min(gripper,key=lambda x:abs(x['wall']-item['wall']))['msg']['feedback']['positions'];rows.append({'wall':item['wall'],'centre_tool_m':local[:3,3].tolist(),'axis_deviation_from_held_model_deg':math.degrees(math.acos(np.clip(abs(local[0,2]),0,1))),'finger_positions_m':f})
result={'samples':rows,'truth_usage':'offline diagnostic only'}
if rows:
 result['median_centre_tool_m']=np.median([x['centre_tool_m'] for x in rows],axis=0).tolist();result['max_axis_deviation_deg']=max(x['axis_deviation_from_held_model_deg'] for x in rows);result['median_finger_positions_m']=np.median([x['finger_positions_m'] for x in rows],axis=0).tolist()
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print({k:v for k,v in result.items() if k!='samples'})
