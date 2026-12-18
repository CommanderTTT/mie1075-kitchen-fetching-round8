#!/usr/bin/env python3
"""Preserve all four sessions; distinguish geometry-only scores and live request failures."""
import json,collections,hashlib,csv,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/blue_final_20261026';root=R/'log/stage4/blue_final_20261026';runs=[]
for pointer in ['development_session.json','development_retry_session.json','test_610_session.json','test_611_session.json']:
 s=Path(json.load(open(root/pointer))['session']);outcome=json.load(open(s/'outcome.json')) if (s/'outcome.json').exists() else {'active_observation_physical_pass':False,'error':(s/'observer.log').read_text()[-900:]};events=json.load(open(s/'events.json')) if (s/'events.json').exists() else [];begin=[x for x in events if x['kind']=='motion_begin'];end=[x for x in events if x['kind']=='motion_end'];resources=json.load(open(s/'resources.json'));runtime=json.load(open(s/'result.json'));lines=(s/'startup.log').read_text().splitlines();sig=[i+1 for i,l in enumerate(lines) if 'SIGINT' in l];seg=[i+1 for i,l in enumerate(lines) if 'Segmentation fault' in l];policy=json.load(open(s/'policy_results.json')) if (s/'policy_results.json').exists() else [];copy=out/'runtime_selected'/pointer.removesuffix('_session.json');copy.mkdir(parents=True,exist_ok=True)
 for name in ['outcome.json','result.json','observer.log','events.json','policy_results.json','active_decision.json','approved_routes.json','shutdown_signals.json']:
  if (s/name).exists():
   if name=='observer.log':(copy/name).write_text(json.dumps({'source':str(s/name),'raw_sha256':hashlib.sha256((s/name).read_bytes()).hexdigest(),'raw_utf8':(s/name).read_text()},indent=2)+'\n')
   else:(copy/name).write_bytes((s/name).read_bytes())
 runs.append({'pointer':pointer,'session':str(s),'outcome':outcome,'runtime':runtime,'decision':json.load(open(s/'active_decision.json')) if (s/'active_decision.json').exists() else None,'motion_segments_completed':len(end),'motion_sim_seconds':sum(b['sim']-a['sim'] for a,b in zip(begin,end)),'collision_states_checked':sum(x['states'] for x in events if x['kind']=='plan_checked'),'system_cpu_peak_percent':max(x['cpu_percent'] for x in resources),'task_rss_sum_peak_gib':max(x['task_sum_rss_bytes'] for x in resources)/2**30,'nvidia_samples':sorted({x.get('nvidia_gpu') for x in resources if x.get('nvidia_gpu')}),'rtf_active_events':(events[-1]['sim']-events[0]['sim'])/(events[-1]['wall']-events[0]['wall']) if len(events)>1 else None,'source_ages_sim':[x['result']['state_age_sim'] for x in policy],'shutdown':{'segfault_lines':seg,'first_sigint_line':min(sig) if sig else None,'only_after_sigint':bool(seg and sig and min(seg)>min(sig))}})
(out/'runtime_summary.json').write_text(json.dumps({'total_sessions':len(runs),'completed_motion_sessions':sum(r['outcome'].get('active_observation_physical_pass',False) for r in runs),'final_request_trials':2,'final_successful_requests':1,'final_failed_requests':1,'note':'Do not drop610 stale-source failure; two600 environment failures had no arm motion; no more simulations this round','runs':runs},indent=2)+'\n')
records=json.load(open(R/'datasets/stage4_blue_final_all_attempts/records.json'));oldhashes=set()
for folder in ['datasets/stage4_active_test_v1','datasets/stage4_active_development_partial','datasets/stage4_taskview_v1','datasets/stage4_roi_v1','datasets/perception_stage2']:
 for r in json.load(open(R/folder/'records.json')):oldhashes.add(hashlib.sha256(np.load(r['capture'])['rgb'].tobytes()).hexdigest())
assert not any(r['rgb_sha256'] in oldhashes for r in records)
(out/'new_data_provenance.json').write_text(json.dumps({'frames':len(records),'layouts':sorted({r['arrangement'] for r in records}),'cross_old_rgb_duplicates':0,'adequately_visible_counts':{c:sum(a['class']==c for r in records for a in r['annotations']) for c in ['yellow_cylinder','blue_box']},'runtime_stale_sample':'g610_decision_initial','not_absent_but_tiny':'g611_decision_initial,24visible pixels; below40px label policy','timing':{'g610_decision_initial':1.128,'g611_decision_initial':.154,'g611_view_55':.169},'unused_prepared_scene':612,'records':records},indent=2)+'\n')
# Historical opened sequence: test confidence-qualified fusion separately from geometry-only fusion.
import sys
sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.active_geometry import MultiViewFusion
oldrecords=json.load(open(R/'datasets/stage4_active_test_v1/records.json'));rr=json.load(open(out/'historical_regression/requests.json'));fused=[]
for group in [510,511]:
 fusion=MultiViewFusion()
 for row in sorted([x for x in rr if x['group']==group and x['class']=='blue_box' and x['method']=='improved_active'],key=lambda x:x['observation_sim']):
  result=dict(row['result']);record=next(r for r in oldrecords if r['name']==row['sample']);tr=record['map_from_base_at_source']['transform'];rot=Rotation.from_quat([tr['rotation'][k] for k in ['x','y','z','w']]);t=np.array([tr['translation'][k] for k in 'xyz'])
  if result['success']:result['position']=(rot.apply(result['position'])+t).tolist()
  if result.get('confidence',0)<.65:result['success']=False
  value=fusion.add(result,row['observation_sim'],'map',row['observation_sim'],row['view']);gt=next((g for g in record['annotations'] if g['class']=='blue_box'),None);err=float(np.linalg.norm(np.array(value['position'])-gt['position_map'])*1000) if value['success'] and gt else None;fused.append({'group':group,'view':row['view'],'raw_confidence':row['result']['confidence'],'fusion':value,'error_mm':err})
(out/'confidence_gated_historical_fusion.json').write_text(json.dumps(fused,indent=2)+'\n')
summary=json.load(open(out/'independent_all_attempts/summary.json'))
with (out/'comparison.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(summary[0]),lineterminator='\n');w.writeheader();w.writerows(summary)
print('sessions',len(runs),'motions',sum(r['motion_segments_completed'] for r in runs),'newframes',len(records))
