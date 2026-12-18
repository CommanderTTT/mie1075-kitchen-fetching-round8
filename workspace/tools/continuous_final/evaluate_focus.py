#!/usr/bin/env python3
"""Stage-wise focused transport qualification. Never labels it a full delivery."""
import argparse,bisect,json,math
from pathlib import Path
import yaml,numpy as np
from transport_geometry import measure,transform
p=argparse.ArgumentParser();p.add_argument('--trial',type=Path,required=True);a=p.parse_args();out=a.trial;raw=Path(json.loads((out/'session.json').read_text())['session'])
def rows(path):return [json.loads(l) for l in path.read_text().splitlines()] if path.exists() else []
E=rows(raw/'continuous_events.jsonl');P=rows(raw/'continuous_journal/poses.jsonl');F=rows(raw/'continuous_journal/tf_snapshots.jsonl');C=rows(raw/'continuous_journal/contacts.jsonl');O=rows(raw/'continuous_journal/odom.jsonl');done=next((e for e in E if e['event']=='action_result' and e.get('success')),None);start=next((e['sim'] for e in E if e['event']=='bt_feedback' and e.get('step')=='RETREAT'),None);attachment=None;model_source=None
for path in sorted(raw.glob('native_check_*_scene.yaml')):
 s=yaml.safe_load(path.read_text())
 for obj in s['robot_state']['attached_collision_objects']:
  if obj['object']['id']=='payload_mustard_bottle':attachment=obj['object'];model_source=str(path);break
 if attachment:break
if (raw/'mustard_loaded_navigation_model.json').exists():attachment=json.loads((raw/'mustard_loaded_navigation_model.json').read_text())['attached_object']['object'];model_source='acknowledged live model snapshot'
samples=[];missing=[];times=[r['source_sim'] for r in P]
for row in F:
 tf=row['transforms'].get('base_footprint<-ur5e_tool0')
 if tf is None or start is None or attachment is None:continue
 st=tf['header']['stamp'];t=st['sec']+st['nanosec']*1e-9
 if t<start:continue
 index=bisect.bisect_left(times,t);v=measure(P[max(0,index-2):index+2],tf,attachment)
 if v:samples.append(v)
 else:missing.append(t)
contacts=[];fingers=set()
for row in C:
 if row['class']!='mustard_bottle':continue
 for contact in row['msg'].get('contact',[]):
  names=[contact.get(k,{}).get('name','') for k in ['collision1','collision2']];other=next((v for v in names if not v.startswith('mustard_bottle::')),'')
  if 'finger_left' in other:fingers.add('left')
  elif 'finger_right' in other:fingers.add('right')
  elif other.startswith('pick_table::'):pass
  else:contacts.append({'sim':row['sim'],'other':other})
bottom=[]
for row in P:
 obj=next((p for p in row['poses'] if p['name']=='mustard_bottle'),None)
 if obj is not None:
  m=transform(obj);bottom.append((row['source_sim'],(m@np.array([0,0,-.09,1]))[2]))
held=[(t,z) for t,z in bottom if done and t>=done['sim']];checks={'focused_complete':any(e['event']=='focused_transport_complete' for e in E),'action_succeeded':bool(done),'physical_lift_gt100mm':bool(bottom) and max(z for t,z in bottom)-.6>=.1,'both_finger_contact':len(fingers)==2,'no_forbidden_contacts':not contacts,'no_evaluator_abort':not (raw/'evaluation_abort.json').exists(),'post_action_hold_ge10sim':bool(held) and held[-1][0]-done['sim']>=10.,'hold_retains_clearance':bool(held) and min(z for t,z in held)>.7,'native_model_samples_available':len(samples)>10,'all_requested_geometry_timestamps_bracketed':not missing,'model_margin_ge0_5mm':bool(samples) and min(v['analytic_containment_margin_m'] for v in samples)>=.0005,'semantic_axis_preserved':bool(samples) and max(v['relative_axis_error_deg'] for v in samples)<90}
result={'scope':'focused pickup/carry or turn only; NOT delivery or full mission','passed':all(checks.values()),'checks':checks,'attachment_source':model_source,'maximum_world_tilt_deg':max((v['world_tilt_deg'] for v in samples),default=None),'maximum_relative_axis_error_deg':max((v['relative_axis_error_deg'] for v in samples),default=None),'maximum_relative_center_error_m':max((v['relative_center_error_m'] for v in samples),default=None),'minimum_analytic_containment_margin_m':min((v['analytic_containment_margin_m'] for v in samples),default=None),'samples':len(samples),'unbracketed_samples':missing,'forbidden_contacts':contacts[:100],'action_done_sim':done['sim'] if done else None,'final_source_sim':P[-1]['source_sim'] if P else None,'profile_applied':any(e['event']=='loaded_profile_applied' for e in E),'raw':str(raw)}
file=out/'focused_transport_acceptance.json';assert not file.exists();file.write_text(json.dumps(result,indent=2,default=lambda v:v.item() if hasattr(v,"item") else str(v)));(out/'focused_transport_samples.json').write_text(json.dumps(samples,indent=2));print(json.dumps(result,indent=2,default=lambda v:v.item() if hasattr(v,"item") else str(v)))
