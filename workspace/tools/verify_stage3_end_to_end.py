#!/usr/bin/env python3
"""Recorded full-mission acceptance. Evaluation-only truth; no ROS/control calls."""
import argparse,csv,hashlib,json,re,subprocess,sys
from pathlib import Path
import numpy as np
import yaml
from analyze_grasp_stage3 import analyze,entity_name
from stage3_evidence_time import align_packets
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--allow-headless',action='store_true');a=p.parse_args();a.session=a.session.resolve();a.output=a.output.resolve();assert a.session.is_relative_to(ROOT) and a.output.is_relative_to(ROOT)
def load(name,default=None):
 f=a.session/(name+'.json')
 rows=json.loads(f.read_text()) if f.exists() else default
 return align_packets(rows,np.asarray(json.loads((a.session/'clock.json').read_text()))) if name in ['contacts','poses_ground_truth'] else rows
physical=a.output.with_name(a.output.stem+'_physical.json')
subprocess.run([sys.executable,str(ROOT/'tools/verify_stage3_placement.py'),str(a.session),'--output',str(physical)],check=True,stdout=subprocess.DEVNULL)
placement=json.loads(physical.read_text());grasp=analyze(a.session);clock=np.asarray(load('clock'));feedback=load('feedback');outcome=load('outcome');source=load('source_snapshot');cleanup=load('result');text=(a.session/'startup.log').read_text(errors='replace');requests=load('target_requests',[]);targets=load('accepted_targets',[])
def sim(wall):return float(np.interp(wall,clock[:,0],clock[:,1]))
transitions=[];previous=None
for row in feedback:
 key=(row['msg']['current_phase'],row['msg']['current_step'])
 if key!=previous:transitions.append({'kind':'feedback','wall':row['wall'],'sim':sim(row['wall']),**row['msg']});previous=key
for row in requests:transitions.append({'kind':'class_request',**row})
for row in targets:
 stamp=row['header']['stamp'];transitions.append({'kind':'rgbd_observation','sim':stamp['sec']+stamp['nanosec']*1e-9,'frame':row['header']['frame_id'],'pose':row['pose']})
if placement.get('release_opening_observed_wall'):transitions.append({'kind':'physical_opening','wall':placement['release_opening_observed_wall'],'sim':sim(placement['release_opening_observed_wall'])})
transitions.sort(key=lambda x:x['sim']);a.output.with_name('event_timeline.json').write_text(json.dumps(transitions,indent=2)+'\n')
nav_start=next((x['wall'] for x in feedback if x['msg']['current_step']=='NAVIGATE_TO_PLACE'),None);nav_end=next((x['wall'] for x in feedback if x['msg']['current_step']=='PREPARE_PLACE'),None);bottoms=[];contacts=[]
if nav_start is not None and nav_end is not None:
 for packet in load('poses_ground_truth'):
  if not nav_start<=packet['wall']<=nav_end:continue
  for obj in packet['data']:
   if obj['name']=='workpiece':
    q=obj['orientation'];zaxis=abs(1-2*(q.get('x',0)**2+q.get('y',0)**2));bottoms.append(obj['position']['z']-.2*zaxis-.03*np.sqrt(max(0,1-zaxis*zaxis)))
 for packet in load('contacts'):
  if not nav_start<=packet['wall']<=nav_end:continue
  names=[entity_name(c.get('collision1'))+' '+entity_name(c.get('collision2')) for c in packet['data'].get('contact',[]) if c.get('position')]
  if any('workpiece' in s and 'finger_left' in s for s in names) and any('workpiece' in s and 'finger_right' in s for s in names):contacts.append(packet['wall'])
post=yaml.safe_load((a.session/'detach_after.yaml').read_text()) if (a.session/'detach_after.yaml').exists() else None
sync=bool(post and not any(x['object']['id']=='target_payload' for x in post['robot_state']['attached_collision_objects']) and sum(x['id']=='target_payload' for x in post['world']['collision_objects'])==1 and 'Stage3 released scene verified:' in text)
docks=[json.loads(f.read_text()) for f in a.session.glob('precision_dock_*.json')];gui=load('gui_window',{});audit=[x for x in load('gui_visibility_audit',[]) if x['wall']<=clock[-1,0]];resources=load('resources',[])
nonfinger_contacts=[]
carry_start=min([x['wall'] for x in feedback if x['msg']['current_step']=='LIFT']+[float('inf')])
for packet in load('contacts'):
 if packet['wall']<carry_start:continue
 for contact in packet['data'].get('contact',[]):
  names=entity_name(contact.get('collision1'))+' '+entity_name(contact.get('collision2'))
  if contact.get('position') and 'workpiece' in names and 'mobile_manipulator::' in names and 'finger_left::' not in names and 'finger_right::' not in names:nonfinger_contacts.append({'wall':packet['wall'],'pair':names})
a.output.with_name(a.output.stem+'_nonfinger_contacts.json').write_text(json.dumps(nonfinger_contacts,indent=2)+'\n')
checks={'no_active_process_crash':not (a.session/'crash_stop.json').exists(),'mission_action_success':placement['action_success'],'yellow_class_request_received':bool(requests and all(x['requested_class']=='yellow_cylinder' for x in requests)),'live_rgbd_targets_accepted':len(targets)>=2,'physical_grasp_lift_retention':grasp['physical_lift_and_retreat_verified'],'transport_retained_above_support':bool(bottoms and min(bottoms)>.65 and contacts),'pickup_and_delivery_navigation_reached':text.count('NavigateToPoseAction: Goal reached.')>=2,'corrected_delivery_dock_verified':bool(docks and docks[-1]['success']),'post_release_scene_synchronized':sync,'release_retreat_stability_physical_acceptance':placement['physical_placement_verified'],'gui_visible':bool(gui.get('viewable') and audit and all(x['viewable'] for x in audit)),'cleaned_without_scope_violations':not cleanup.get('permission_scope_violations') and not cleanup.get('remaining_owned_processes')}
unchanged=all((ROOT/name).exists() and hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==value for name,value in source['sha256'].items() if name.startswith('src/'))
checks['gui_visible_or_explicit_headless_policy']=checks.pop('gui_visible') or a.allow_headless
checks['tested_control_source_unchanged']=unchanged
checks['no_nonfinger_payload_contact_after_lift']=not nonfinger_contacts
events=[json.loads(line) for line in (a.session/'process_events.jsonl').read_text().splitlines()] if (a.session/'process_events.jsonl').exists() else []
shutdown={'process_exit_events':[e for e in events if e['kind']=='exit' and e['returncode'] not in [0,-2,130]],'signals':load('shutdown_signals',{}),'defect_separate_from_physical_acceptance':True}
result={'shutdown':shutdown,'session':str(a.session),'test_commit':source['head'],'checks':checks,'full_end_to_end_acceptance':all(checks.values()),'runtime_source_unchanged':unchanged,'truth_usage':'independent saved-data evaluation only','physical':placement,'grasp':grasp,'accepted_rgbd_targets':targets,'requested_classes':requests,'transport':{'minimum_cylinder_bottom_m':min(bottoms) if bottoms else None,'bilateral_contact_packets':len(contacts),'wall_seconds':nav_end-nav_start if nav_start is not None and nav_end is not None else None},'delivery_dock':docks[-1] if docks else None,'gui_audit_samples':len(audit),'wall_seconds_including_cleanup':cleanup['wall_seconds_including_cleanup'],'sim_seconds_observed':float(clock[-1,1]-clock[0,1]),'average_rtf':float((clock[-1,1]-clock[0,1])/(clock[-1,0]-clock[0,0])),'cpu_percent_mean':float(np.mean([x['cpu_percent'] for x in resources])) if resources else None,'memory_percent_peak':max([x['host_memory_percent'] for x in resources],default=None),'task_rss_sum_peak_bytes':max([x['task_sum_rss_bytes'] for x in resources],default=None)}
a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({'checks':checks,'full_end_to_end_acceptance':result['full_end_to_end_acceptance'],'test_commit':source['head']},indent=2))
