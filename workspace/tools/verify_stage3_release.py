#!/usr/bin/env python3
"""Offline focused physical acceptance; never feeds truth to robot control."""
import argparse,json,subprocess,sys,math
from pathlib import Path
import numpy as np
from analyze_grasp_stage3 import entity_name
from stage3_evidence_time import align_packets
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--allow-headless',action='store_true');a=p.parse_args();assert a.output.resolve().is_relative_to(ROOT)
subprocess.run([sys.executable,str(ROOT/'tools/verify_stage3_placement.py'),str(a.session),'--output',str(a.output)],check=True,stdout=subprocess.DEVNULL)
r=json.loads(a.output.read_text());load=lambda name:align_packets(json.loads((a.session/(name+'.json')).read_text()),np.array(json.loads((a.session/'clock.json').read_text()))) if name in ['contacts','poses_ground_truth'] else json.loads((a.session/(name+'.json')).read_text());f=load('feedback');starts=[x['wall'] for x in f if x['msg'].get('current_step')=='RETREAT'];ends=[x['wall'] for x in f if x['msg'].get('current_step')=='EXECUTE_PLACE'];samples=[]
if starts and ends:
 for row in load('poses_ground_truth'):
  if not min(starts)<=row['wall']<=min(ends):continue
  for obj in row['data']:
   if obj['name']!='workpiece':continue
   q=obj['orientation'];axis=abs(1-2*(q.get('x',0)**2+q.get('y',0)**2));samples.append(obj['position']['z']-.2*axis-.03*math.sqrt(max(0,1-axis*axis)))
bilateral=0
for row in load('contacts'):
 if not starts or not ends or not min(starts)<=row['wall']<=min(ends):continue
 names=[entity_name(c.get('collision1'))+' '+entity_name(c.get('collision2')) for c in row['data'].get('contact',[]) if c.get('position')]
 bilateral+=any('finger_left' in s and 'workpiece' in s for s in names) and any('finger_right' in s and 'workpiece' in s for s in names)
r['mode']='focused physical close/lift/release/retreat';r['target_requests']=json.loads((a.session/'target_requests.json').read_text()) if (a.session/'target_requests.json').exists() else [];r['accepted_perception_targets']=len(json.loads((a.session/'perception.json').read_text())) if (a.session/'perception.json').exists() else 0;r['maximum_physical_bottom_before_descent_m']=max(samples) if samples else None;r['physical_lift_above_container_floor_m']=max(samples)-.38 if samples else None;r['bilateral_contact_packets_before_descent']=bilateral;r['gui_viewable_evidence']=json.loads((a.session/'gui_window.json').read_text()) if (a.session/'gui_window.json').exists() else None
r['gui_required']=not a.allow_headless
nonfinger=[];lift_start=min([x['wall'] for x in f if x['msg'].get('current_step')=='LIFT']+[float('inf')])
for packet in load('contacts'):
 if packet['wall']<lift_start:continue
 for contact in packet['data'].get('contact',[]):
  names=entity_name(contact.get('collision1'))+' '+entity_name(contact.get('collision2'))
  if contact.get('position') and 'workpiece' in names and 'mobile_manipulator::' in names and 'finger_left::' not in names and 'finger_right::' not in names:nonfinger.append({'wall':packet['wall'],'pair':names})
r['nonfinger_payload_contacts_after_lift']=nonfinger
r['accepted_rgbd_requests']=(a.session/'startup.log').read_text().count('Stage3 accepted yellow_cylinder observation')
r['focused_physical_acceptance']=bool(r['physical_placement_verified'] and not nonfinger and r['accepted_rgbd_requests']>0 and samples and max(samples)>.48 and bilateral and (a.allow_headless or r['gui_viewable_evidence']));a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
