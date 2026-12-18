#!/usr/bin/env python3
"""Evaluate recorded contact entries against recorded feedback; never controls ROS."""
import bisect,collections,csv,json
from pathlib import Path
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/expanded_20261026';rows=[];summaries=[]
for trial in json.load(open(out/'trial_ledger_v2.json')):
 if trial['classification']=='running':continue
 evidence=Path(trial['analysis_result']);contacts=json.load(open(evidence.with_name('result_nonfinger_contacts.json')));feedback=json.load(open(Path(trial['session'])/'feedback.json'));times=[r['wall'] for r in feedback]
 for c in contacts:
  i=bisect.bisect_right(times,c['wall'])-1;f=feedback[i] if i>=0 else None
  rows.append({'trial_id':trial['trial_id'],'scenario_id':trial['scenario_id'],'wall':c['wall'],'pair':c['pair'],'last_reported_step':f['msg']['current_step'] if f else None,'feedback_age_wall_seconds':c['wall']-f['wall'] if f else None})
 cc=[r for r in rows if r['trial_id']==trial['trial_id']]
 if cc:summaries.append({'trial_id':trial['trial_id'],'scenario_id':trial['scenario_id'],'entries':len(cc),'phase_counts':dict(collections.Counter(r['last_reported_step'] for r in cc)),'pair_counts':dict(collections.Counter(r['pair'] for r in cc))})
(out/'nonfinger_contact_phases.json').write_text(json.dumps({'trials':summaries,'entries':rows,'unit':'Repeated physical sensor contact entries, not independent collision events; phase from most recent action feedback.'},indent=2)+'\n')
print(json.dumps(summaries,indent=2))
