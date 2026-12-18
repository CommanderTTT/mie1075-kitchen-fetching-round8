#!/usr/bin/env python3
import os
"""Strict independent initial-point navigation gates, layered on physical verifier.
Never imported by runtime. Missing evidence rejects rather than assumes success.
"""
import argparse,json,math,subprocess,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];D=Path(os.environ.get('THREE_OBJECT_EVIDENCE_ROOT',str(R/'docs/verification/three_object_completion_20261028'))).resolve()
p=argparse.ArgumentParser();p.add_argument('--id',required=True);a=p.parse_args();t=next(x for x in json.load(open(D/'trials.json')) if x['id']==a.id);assert t['kind']=='mission';s=Path(t['session']);out=D/a.id
for script in ['verify_short_object_trial.py','verify_loaded_placement_v2.py']:
 subprocess.run([sys.executable,str(R/'tools'/script),'--id',a.id,'--evidence-root',str(D)],check=True,stdout=subprocess.DEVNULL)
def read(name,default):
 f=s/name;return json.load(open(f)) if f.exists() else default
v=json.load(open(out/'placement_result.json'));mf=read('manifest.json',{});initial=read('initial_request.json',{});poses=read('poses_ground_truth.json',[]);feedback=json.load(open(out/'physical_result.json'))['phase_events'];nav=[json.loads(x) for x in (s/'navigation_events.jsonl').read_text().splitlines()] if (s/'navigation_events.jsonl').exists() else [];request_wall=initial.get('wall',-1);request_sim=initial.get('sim',-1);start=next((e for e in poses if e['wall']>=request_wall),None);grasp=next((x['wall'] for x in feedback if x['step'] in ['PLAN_GRASP','PREGRASP','GRASP']),math.inf)
def entity(row,name):return next((x for x in row['data'] if x['name']==name),None)
def xy(obj):return np.array([obj['position'].get(k,0.) for k in ['x','y']])
def quaternion(obj):return [obj['orientation'].get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]
robot=entity(start,'mobile_manipulator') if start else None;initial_distance=float(np.linalg.norm(xy(robot)-[-4,0])) if robot else None;yaw=float(Rotation.from_quat(quaternion(robot)).as_euler('xyz')[2]) if robot else None
pickup=[(e,entity(e,'mobile_manipulator')) for e in poses if request_wall<=e['wall']<grasp];path=[xy(o) for _,o in pickup if o];length=float(sum(np.linalg.norm(b-a) for a,b in zip(path,path[1:])));displacement=float(np.linalg.norm(path[-1]-path[0])) if path else 0
first_nav=next((e for e in nav if e['event']=='goal_sent'),None);requests=read('target_requests.json',[]);receipt=any(r.get('requested_class')==initial.get('wire_request') and r['sim']<=first_nav['clock_sim'] and initial.get('sim',math.inf)<first_nav['clock_sim'] for r in requests) if first_nav else False
q={}
for e in read('joint_states.json',[]):
 if e['wall']>request_wall:break
 q.update(zip(e['msg']['name'],e['msg']['position']))
names=['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];stowed=all(n in q and abs(math.remainder(q[n]-x,2*math.pi))<.03 for n,x in zip(names,[0,-1.5708,1.5708,0,0,0]));empty=not read('evaluation_start_scene.json',{}).get('scene',{}).get('robot_state',{}).get('attached_collision_objects',[{}])
objects={c:entity(start,c) if start else None for c in ['mustard_bottle','salt_jar','tea_box']};registry=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'];supported=all(o and abs(o['position'].get('z',0)-(.6+registry[c]['height']/2))<.01 for c,o in objects.items());initial_tilts={c:float(np.degrees(np.arccos(np.clip(Rotation.from_quat(quaternion(o)).as_matrix()[2,2],-1,1)))) for c,o in objects.items() if o};clear=all(o and not(4.2<xy(o)[0]<4.8 and -4.3<xy(o)[1]<-3.7) for o in objects.values());unchanged={}
for c,o in objects.items():
 if c==mf.get('target_class'):continue
 last=entity(poses[-1],c) if poses else None;unchanged[c]=float(np.linalg.norm(xy(last)-xy(o))) if last and o else None
checks={'placement_and_physical_mission':v['full_mission_acceptance'],'formal_fixture':mf.get('formal_acceptance_eligible',False),'initial_robot_xy_le5cm':initial_distance is not None and initial_distance<.05,'initial_robot_yaw_le2deg':yaw is not None and abs(yaw)<math.radians(2),'initial_stowed_measured':stowed,'initial_empty_no_attached_object':empty,'all_three_supported_at_request':supported,'all_three_initially_upright_le5deg':len(initial_tilts)==3 and all(t<5 for t in initial_tilts.values()),'delivery_region_initially_clear':clear,'initial_request_received_before_nav':receipt,'pickup_actual_path_ge8m':length>=8,'pickup_actual_displacement_ge8m':displacement>=8,'nav_goals_and_success_results':len([e for e in nav if e['event']=='goal_sent'])>=2 and len([e for e in nav if e['event']=='result' and e.get('result_code')==4])>=2,'nonrequested_objects_stationary_le5mm':all(x is not None and x<.005 for x in unchanged.values())}
result={'trial':a.id,'source_commit':t['source_commit'],'initial_request':initial,'request_order_policy':'Publication strictly earlier than first Nav simulation time; matching subscriber receipt no later than Nav time. Same-tick receipt/goal is causally ordered by frozen observer receipt-guard-before-checkpoint tick; no guessed wall timestamp or time tolerance.','checks':checks,'three_object_initial_point_acceptance':all(checks.values()),'initial_xy_error_m':initial_distance,'initial_yaw_rad':yaw,'initial_object_tilts_deg':initial_tilts,'pickup_path_length_m':length,'pickup_displacement_m':displacement,'other_object_displacement_m':unchanged,'navigation_events':nav,'physical_verification':v,'scope':'Ground truth used only for independent evaluation, never runtime selection or control; fresh server per trial.'};(out/'full_acceptance.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
