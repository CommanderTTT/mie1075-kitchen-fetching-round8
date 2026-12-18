#!/usr/bin/env python3
"""Independent saved-data failure timing review; never edits frozen inputs."""
import json,csv,bisect,math,collections,os
from pathlib import Path
import numpy as np
from stage3_evidence_time import align_packets
from analyze_grasp_stage3 import entity_name
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/overnight_reliability_speed/frozen_failure_review';D.mkdir(exist_ok=False)
ledger=json.load(open(R/'docs/verification/stage4/expanded_20261026/trial_ledger_v2.json'));metrics={x['trial_id']:x for x in csv.DictReader(open(R/'docs/verification/stage4/expanded_20261026/expanded_metrics.csv'))};rows=[]
for trial in ledger:
 s=Path(trial['session']);clock=np.array(json.load(open(s/'clock.json')));feedback=json.load(open(s/'feedback.json'));ft=[x['wall'] for x in feedback];phase=lambda t:feedback[bisect.bisect_right(ft,t)-1]['msg']['current_step'] if ft and t>=ft[0] else 'STARTUP';starts={}
 for x in feedback:starts.setdefault(x['msg']['current_step'],x['wall'])
 vals=collections.defaultdict(list);first=None;nav=starts.get('NAVIGATE_TO_PLACE')
 for p in align_packets(json.load(open(s/'poses_ground_truth.json')),clock):
  obj=next((x for x in p['data'] if x['name']=='workpiece'),None)
  if not obj:continue
  q=obj['orientation'];tilt=math.degrees(math.acos(np.clip(abs(1-2*(q.get('x',0)**2+q.get('y',0)**2)),-1,1)));step=phase(p['wall']);vals[step].append(tilt)
  if step=='NAVIGATE_TO_PLACE' and tilt>8.53 and first is None:first={'sim':float(np.interp(p['wall'],clock[:,0],clock[:,1])),'seconds_after_transport':float(np.interp(p['wall'],clock[:,0],clock[:,1])-np.interp(nav,clock[:,0],clock[:,1])),'tilt_deg':tilt}
 contacts=[]
 for p in align_packets(json.load(open(s/'contacts.json')),clock):
  if p['wall']<starts.get('LIFT',float('inf')):continue
  for c in p['data'].get('contact',[]):
   names=entity_name(c.get('collision1'))+' '+entity_name(c.get('collision2'))
   if c.get('position') and 'workpiece' in names and 'mobile_manipulator::' in names and 'finger_left::' not in names and 'finger_right::' not in names:contacts.append({'phase':phase(p['wall']),'pair':names,'sim':float(np.interp(p['wall'],clock[:,0],clock[:,1]))})
 m=metrics[trial['trial_id']];row={'id':trial['trial_id'],'strict_success':m['classification']=='success','failure_stage':m['failure_stage'],'transport_peak_tilt_deg':max(vals.get('NAVIGATE_TO_PLACE',[0])) if nav is not None else None,'dock_peak_tilt_deg':max(vals.get('PRECISION_DOCK',[0])) if 'PRECISION_DOCK' in vals else None,'first_transport_over_8_53deg':first,'nonfinger_contact_count':len(contacts),'first_nonfinger':contacts[0] if contacts else None,'nonfinger_phase_counts':dict(collections.Counter(x['phase'] for x in contacts)),'nonfinger_pairs':sorted(set(x['pair'] for x in contacts)),'phase_peak_tilt_deg':{k:max(v) for k,v in vals.items()},'ground_truth_usage':'offline evaluation only;8.53deg is diagnostic marker, not modified runtime safety threshold'};rows.append(row)
 (D/'progress.json').write_text(json.dumps({'processed':len(rows),'total':len(ledger)},indent=2)+'\n')
(D/'trials.json').write_text(json.dumps(rows,indent=2)+'\n');groups={}
for group in ['success','placement_or_tipping','nonfinger_payload_contact','perception']:
 a=[x for x in rows if (x['strict_success'] if group=='success' else x['failure_stage']==group)];v=[x['transport_peak_tilt_deg'] for x in a if x['transport_peak_tilt_deg'] is not None];groups[group]={'n':len(a),'transport_observed':len(v),'transport_peak_median_deg':float(np.median(v)) if v else None,'nonfinger_contact_trials':sum(bool(x['nonfinger_contact_count']) for x in a)}
(D/'summary.json').write_text(json.dumps(groups,indent=2)+'\n');print(json.dumps(groups,indent=2))
