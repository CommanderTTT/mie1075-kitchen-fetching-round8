#!/usr/bin/env python3
"""Independent physical evidence analysis. Never imported by runtime control."""
import argparse,json,math,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_execution_20261027';p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--evidence-root',type=Path,default=D);a=p.parse_args();D=a.evidence_root.resolve();assert D.is_relative_to(R/'docs/verification');trial=next(x for x in json.load(open(D/'trials.json')) if x['id']==a.id);s=Path(trial['session']);manifest=json.load(open(s/'manifest.json'));cls=manifest['target_class'];spec=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][cls];rows=[]
def seconds(t):return float(t.get('sec',0))+float(t.get('nsec',t.get('nanosec',0)))*1e-9
for frame in json.load(open(s/'poses_ground_truth.json')):
 obj=next((v for v in frame['data'] if v['name']==cls),None)
 if obj is None:continue
 q=obj['orientation'];axis=Rotation.from_quat([q.get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]).as_matrix()[:,2];pos=[obj['position'].get(k,0.) for k in 'xyz'];tilt=math.degrees(math.acos(np.clip(axis[2],-1,1)));extent=(float(np.abs(Rotation.from_quat([q.get(k,1. if k=='w' else 0.) for k in ['x','y','z','w']]).as_matrix()[2])@np.array([spec['width']/2,spec['depth']/2,spec['height']/2])) if spec.get('shape')=='box' else spec['height']/2*abs(axis[2])+spec['radius']*math.sqrt(max(0.,1-axis[2]**2)));rows.append({'sim':seconds(frame['header']['stamp']),'wall':frame['wall'],'position':pos,'tilt_deg':tilt,'conservative_bottom_z':pos[2]-extent})
contact_counts=collections.Counter();bilateral=[];forbidden=[];body_bilateral=[]
for packet in json.load(open(s/'contacts.json')):
 left=right=body_left=body_right=False
 for contact in packet['data'].get('contact',[]):
  c1=contact.get('collision1',{}).get('name','');c2=contact.get('collision2',{}).get('name','');names=c1+' '+c2
  if cls not in names:continue
  l='finger_left' in names;r='finger_right' in names;left|=l;right|=r
  object_name=c1 if cls in c1 else c2;body='::body' in object_name
  body_left|=l and body;body_right|=r and body
  if l or r:contact_counts['finger_body' if body else 'finger_other_part']+=1
  elif 'mobile_manipulator' in names:contact_counts['forbidden_robot']+=1;forbidden.append({'wall':packet['wall'],'names':names})
  elif 'pick_table' in names:contact_counts['pickup_support']+=1
  elif 'place_table' in names:contact_counts['delivery_support']+=1
 if left and right:bilateral.append(packet['wall'])
 if body_left and body_right:body_bilateral.append(packet['wall'])
feedback=json.load(open(s/'feedback.json'));events=[]
for x in feedback:
 step=x['msg']['current_step']
 if not events or events[-1]['step']!=step:events.append({'wall':x['wall'],'step':step,'index':x['msg']['step_index']})
lift_event=next((x for x in events if x['step']=='LIFT'),None);post=[r for r in rows if lift_event and r['wall']>=lift_event['wall']];placement_start=next((e['wall'] for e in events if e['step']=='EXECUTE_PLACE'),None);hold=[r for r in post if trial['kind']!='mission' or placement_start is None or r['wall']<placement_start];last=hold[-1]['sim'] if hold else None;tail=[r for r in hold if r['sim']>=last-10] if hold else [];lift_clear=max([r['conservative_bottom_z']-.6 for r in post],default=0.);retained=bool(tail and tail[-1]['sim']-tail[0]['sim']>=9.8 and min(r['conservative_bottom_z'] for r in tail)>.65);outcome=json.load(open(s/'outcome.json'));action_success=bool((outcome.get('result') or {}).get('result',{}).get('success',False));pickup=bool(action_success and bilateral and body_bilateral and lift_clear>.05 and retained and not forbidden)
strict_path=D/trial['id']/'placement_result.json';strict=json.load(open(strict_path)) if strict_path.exists() else {};full=bool(trial['kind']=='mission' and strict.get('source_commit')==trial['source_commit'] and strict.get('full_mission_acceptance'))
result={'trial':trial['id'],'class':cls,'source_commit':trial['source_commit'],'session':str(s),'requested_identity':'runtime manifest target class plus accepted RGB-D record; not ground-truth control','action_outcome':outcome,'phase_events':events,'physical_contact_categories':dict(contact_counts),'bilateral_contact_packets':len(bilateral),'bilateral_body_contact_packets':len(body_bilateral),'first_bilateral_wall':bilateral[0] if bilateral else None,'forbidden_contacts':forbidden,'max_lift_bottom_clearance_m':lift_clear,'post_lift_observed_sim_seconds':post[-1]['sim']-post[0]['sim'] if post else 0.,'last10sim_retained_above_support':retained,'max_tilt_post_lift_deg':max([r['tilt_deg'] for r in post],default=None),'final_pose':rows[-1] if rows else None,'pickup_physical_acceptance':pickup,'delivery_executed':any(e['step']=='EXECUTE_PLACE' for e in events),'physical_grasp_and_lift_observed':bool(body_bilateral and lift_clear>.05),'retention_window_ends_before_placement':trial['kind']=='mission','full_mission_acceptance':full,'full_mission_acceptance_source':'placement_result.json (separate strict verifier)' if full else None,'scope':'Independent body contact/lift/retention evidence. Full mission pickup retention window ends BEFORE placement, since intentional release is not a pickup-retention failure. Full acceptance is only copied from matching-source strict placement_result.json, never inferred from controller success.'}
folder=D/trial['id'];folder.mkdir(exist_ok=True);(folder/'physical_result.json').write_text(json.dumps(result,indent=2)+'\n');(folder/'object_timeseries.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(result,indent=2))
