#!/usr/bin/env python3
"""Independent strict release/retreat verification; never used for robot control."""
import argparse,json,math
from pathlib import Path
import numpy as np,yaml
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_transport_delivery_v2'
p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--evidence-root',type=Path,default=D);a=p.parse_args();D=a.evidence_root.resolve();assert D.is_relative_to(R/'docs/verification');t=next(x for x in json.load(open(D/'trials.json')) if x['id']==a.id);s=Path(t['session']);f=D/a.id;v=json.load(open(f/'physical_result.json'));rows=json.load(open(f/'object_timeseries.json'));outcome=json.load(open(s/'outcome.json'));finish=outcome.get('finished_sim');action=bool((outcome.get('result') or {}).get('result',{}).get('success'));spec=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][v['class']]
clock=json.load(open(s/'clock.json'));last_clock_sim=float(clock[-1][1]) if clock else -math.inf;stops=json.load(open(s/'shutdown_signals.json')).get('signals',[]) if (s/'shutdown_signals.json').exists() else [];first_stop_wall=min((x['wall'] for x in stops),default=math.inf);all_post=[r for r in rows if finish is not None and r['sim']>=finish];post=[r for r in all_post if r['wall']<first_stop_wall and r['sim']<=last_clock_sim];duration=post[-1]['sim']-post[0]['sim'] if len(post)>1 else 0.;bound=spec['radius']+spec['height']/2*math.sin(math.radians(5));inside=bool(post and all(4.22+bound<r['position'][0]<4.78-bound and -4.23+bound<r['position'][1]<-3.77-bound for r in post));upright=bool(post and max(r['tilt_deg'] for r in post)<5);support=bool(post and all(abs(r['position'][2]-(.38+spec['height']/2))<.015 for r in post));drift=max((float(np.linalg.norm(np.array(r['position'])-post[0]['position'])) for r in post),default=None)
scene=yaml.safe_load((s/'detach_after.yaml').read_text()) if (s/'detach_after.yaml').exists() else {};world=sum(x.get('id')=='target_payload' for x in scene.get('world',{}).get('collision_objects',[]));attached=sum(x.get('object',{}).get('id')=='target_payload' for x in scene.get('robot_state',{}).get('attached_collision_objects',[]));sync=bool(scene and world==1 and attached==0)
end={}
for e in json.load(open(s/'joint_states.json')):
 m=e['msg'];stamp=m['header']['stamp'];st=stamp['sec']+stamp['nanosec']*1e-9
 if finish is not None and st>=finish and st<=last_clock_sim and e['wall']<first_stop_wall:
  for name,pos in zip(m['name'],m['position']):end[name]=pos
names=['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];stowed=all(n in end and abs(math.remainder(end[n]-target,2*math.pi))<.03 for n,target in zip(names,[0,-1.5708,1.5708,0,0,0]));opened=all(end.get(n,0)>.035 for n in ['finger_left_joint','finger_right_joint'])
wall_contacts=[];floor_contacts=0
for packet in json.load(open(s/'contacts.json')):
 for contact in packet['data'].get('contact',[]):
  names_contact=contact.get('collision1',{}).get('name','')+' '+contact.get('collision2',{}).get('name','')
  if v['class'] not in names_contact:continue
  if 'place_table' in names_contact:
   if 'base_col' in names_contact:floor_contacts+=1
   else:wall_contacts.append({'wall':packet['wall'],'names':names_contact})
steps={x['step'] for x in v['phase_events']};retreat=action and {'CLEAR_RELEASE','RETREAT_PLACE','STOW_ARM_PLACE'}.issubset(steps) and stowed;safe=not v['forbidden_contacts'];checks={'action_completed':action,'bilateral_physical_hold':v['bilateral_body_contact_packets']>0,'actual_gripper_open':opened,'released_scene_attached0_world1':sync,'retreat_and_measured_stow':retreat,'inside_container':inside,'supported_height':support,'upright_below5deg':upright,'post_retreat_duration_ge10sim':duration>=10,'post_retreat_drift_le5mm':drift is not None and drift<=.005,'no_forbidden_robot_contact':safe,'no_container_wall_contact':not wall_contacts,'physical_container_floor_contact':floor_contacts>0};manifest=json.load(open(s/'manifest.json'));container_audit={'enabled':bool(manifest.get('container_contact_audit')),'scope':'earlier trials have payload contacts only, not all robot/container contacts'}
if container_audit['enabled']:
 packets=json.load(open(s/'container_contacts.json')) if (s/'container_contacts.json').exists() else [];bad=[];after=[]
 for packet in packets:
  header=packet['data'].get('header',{}).get('stamp',{});ct=float(header.get('sec',0))+float(header.get('nsec',header.get('nanosec',0)))*1e-9
  if finish is not None and ct>=finish and ct<=last_clock_sim and packet['wall']<first_stop_wall:after.append(ct)
  for contact in packet['data'].get('contact',[]):
   names_contact=contact.get('collision1',{}).get('name','')+' '+contact.get('collision2',{}).get('name','')
   if 'mobile_manipulator::' in names_contact:bad.append({'wall':packet['wall'],'names':names_contact})
 span=max(after)-min(after) if len(after)>1 else 0.;checks.update(container_contact_stream_recorded=len(packets)>10,container_no_robot_contact=not bad,container_contact_post_stow_ge10sim=span>=10);container_audit.update(packets=len(packets),robot_contact_records=bad,post_stow_stream_sim_s=span,scope='all5container collision contact events; SDF nominal50Hz, recording throttled50ms wall; actual publication rate not assumed; sensor only, no physics/control changes')
result={'trial':a.id,'checks':checks,'focused_placement_acceptance':all(checks.values()),'full_mission_acceptance':False,'stability_window_policy':'after completed arm stow, before first shutdown signal and no later than last observed ROS simulation clock','all_recorded_post_stow_sim_seconds':all_post[-1]['sim']-all_post[0]['sim'] if len(all_post)>1 else 0.,'container_floor_contact_records':floor_contacts,'container_wall_contact_records':wall_contacts,'post_retreat_sim_seconds':duration,'container_contact_audit':container_audit,'post_retreat_drift_m':drift,'max_post_retreat_tilt_deg':max((r['tilt_deg'] for r in post),default=None),'source_commit':t['source_commit'],'raw_session':str(s),'scope':'initialized-held local placement; no claim of pickup or complete mission; Gazebo pose used only for evaluation'};
# Whole-mission gates are evaluated independently of local placement setup.
if t['kind']=='mission':
 events=v['phase_events'];lift=next((e['wall'] for e in events if e['step']=='LIFT'),None);placing=next((e['wall'] for e in events if e['step']=='EXECUTE_PLACE'),None);held=[r for r in rows if lift is not None and placing is not None and lift<=r['wall']<placing];physical_lift=bool(held and max(r['conservative_bottom_z']-.6 for r in held)>.05)
 perception=json.load(open(s/'perception.json'));valid=[r for r in perception if r.get('success') and r.get('requested_class')==v['class'] and r.get('detected_class')==v['class']];requests=json.load(open(s/'target_requests.json'));accepted=json.load(open(s/'accepted_targets.json'));dock=[json.load(open(p)) for p in s.glob('precision_dock_*.json')];pickup_dock=[json.load(open(p)) for p in s.glob('precision_pickup_*.json')];support_events={e['step'] for e in events}
 def requested_class(row):
  raw=row.get('requested_class','')
  try:return json.loads(raw).get('class','') if raw.startswith('{') else raw
  except(ValueError,AttributeError):return ''
 complete_gates={'requested_correct_class':any(requested_class(r)==v['class'] for r in requests),'live_rgbd_identified_localized':bool(valid and accepted),'pickup_navigation_and_precision':bool('REACH_PICKUP' in support_events and any(r.get('success') for r in pickup_dock)),'physical_lift_from_pickup':physical_lift,'physical_body_hold':v['bilateral_body_contact_packets']>0,'loaded_transport_to_delivery':bool('NAVIGATE_TO_PLACE' in support_events and any(r.get('success') for r in dock)),'placement_release_retreat_stability':result['focused_placement_acceptance']}
 result['full_mission_gates']=complete_gates;result['full_mission_acceptance']=all(complete_gates.values());result['scope']='complete runtime RGB-D/navigation/physical mission; simulator pose is independent evaluation only'
(f/'placement_result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
