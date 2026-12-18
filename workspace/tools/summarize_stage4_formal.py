#!/usr/bin/env python3
"""Formal saved-trial summary, phase timelines and plots; never controls ROS/Gazebo."""
import os,json,csv,math
from pathlib import Path
import numpy as np
from stage3_evidence_time import align_packets
R=Path(__file__).resolve().parents[1];base=R/'docs/verification/stage4';out=base/'formal_resume_20261026';os.environ.setdefault('MPLCONFIGDIR',str(R/'log/stage4/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ledger=json.loads((base/'trial_ledger.json').read_text());assert not any(x['classification']=='running' for x in ledger),'Wait for active trial before final summary'
metrics=json.loads((base/'trial_metrics.json').read_text());details=[];timeline=[]
for i,item in enumerate(ledger,1):
 s=Path(item['session']);clock=np.array(json.loads((s/'clock.json').read_text()));poses=align_packets(json.loads((s/'poses_ground_truth.json').read_text()),clock);pt=np.array([p['wall'] for p in poses]);feedback=json.loads((s/'feedback.json').read_text());outcome=json.loads((s/'outcome.json').read_text());result=json.loads(Path(item.get('analysis_result',str(Path(item['folder'])/'result.json'))).read_text());action=(outcome.get('result') or {}).get('result',{})
 row={'trial_number':i,'trial_id':item['trial_id'],'robot_spawn':item['config']['robot_spawn'],'object_nominal':item['config']['settled_object_nominal'],'class':item['config']['requested_class'],'method':item['config']['method'],'source_commit':item['source_commit'],'classification':item['classification'],'failure_reason':action.get('failure_reason'),'action_success':action.get('success'),'physical_checks':result['checks'],'post_retreat_stability_sim_seconds':result.get('physical',{}).get('observed_post_action_sim_seconds'),'upright_stability_pass':result.get('physical',{}).get('post_retreat_stable_upright_verified'),'dock_errors':{},'phase_events':[]}
 for mode in ['pickup','dock']:
  fs=sorted(s.glob('precision_'+mode+'_*.json'))
  if not fs:continue
  d=json.loads(fs[-1].read_text());samples=d.get('samples',[]);rec={'success':d['success'],'estimated_final_pose':d.get('last_estimate'),'requested_pose':d['goal']}
  if samples:
   wall=samples[-1]['wall'];packet=poses[int(np.argmin(abs(pt-wall)))];robot=next(x for x in packet['data'] if x['name']=='mobile_manipulator');q=robot['orientation'];yaw=math.atan2(2*(q.get('w',1)*q.get('z',0)+q.get('x',0)*q.get('y',0)),1-2*(q.get('y',0)**2+q.get('z',0)**2));g=d['goal'];rec.update(truth_xy_error_mm=1000*math.hypot(robot['position']['x']-g[0],robot['position']['y']-g[1]),truth_yaw_error_deg=math.degrees(abs((yaw-g[2]+math.pi)%(2*math.pi)-math.pi)),truth_pose=[robot['position']['x'],robot['position']['y'],yaw],truth_sample_delta_wall_seconds=float(packet['wall']-wall))
  row['dock_errors'][mode]=rec
 previous=None
 for f in feedback:
  key=(f['msg']['current_phase'],f['msg']['current_step'])
  if key==previous:continue
  previous=key;row['phase_events'].append({'trial_id':item['trial_id'],'phase':key[0],'step':key[1],'wall_monotonic':f['wall'],'sim':float(np.interp(f['wall'],clock[:,0],clock[:,1]))})
 timeline.extend(row['phase_events']);details.append(row)
counts={c:sum(r['classification']==c for r in ledger) for c in ['success','failed','incomplete','invalid']};attempted=len(ledger);safe=sum(r['action_success'] is False for r in details);physical_tip=sum(r['action_success'] is True and not r['upright_stability_pass'] for r in details)
summary={'physical_trials':attempted,'counts':counts,'observed_success_fraction':counts['success']/attempted if attempted else None,'sample_scope':'Controlled simulator conditions, one attempt per cell; not a reliability estimate. Stage3 historical success and fast tests excluded.','new_trials_this_round':len([r for r in ledger if r['trial_id'].startswith('20261026')]),'action_level_safety_stops':safe,'completed_action_but_physical_upright_failures':physical_tip,'wall_total_seconds':sum(x['wall_seconds'] for x in metrics),'rtf_by_trial':[x['average_rtf'] for x in metrics],'collision_scope':'Payload contact packets only; no claim of complete mobile-base/environment contact coverage. Planner footprint failures are separate planning-only findings.','trials':details}
(out/'formal_results.json').write_text(json.dumps(summary,indent=2)+'\n')
with (out/'mission_phase_timeline.csv').open('w') as f:w=csv.DictWriter(f,lineterminator='\n',fieldnames=list(timeline[0]));w.writeheader();w.writerows(timeline)
# Raw counts, never a percentage without the denominator.
fig,axs=plt.subplots(1,3,figsize=(12,3.8));colors=['#228833' if x['classification']=='success' else '#cc6677' for x in metrics];labels=[f'T{i+1}\n{x["robot"]}/{x["object"]}' for i,x in enumerate(metrics)]
axs[0].bar(range(len(labels)),[x['wall_seconds'] for x in metrics],color=colors);axs[0].set_ylabel('Wall runtime incl. cleanup (s)');axs[1].bar(range(len(labels)),[x['average_rtf'] for x in metrics],color=colors);axs[1].set_ylabel('Measured average RTF');axs[2].bar(['success','failed','incomplete'],[counts[k] for k in ['success','failed','incomplete']],color=['#228833','#cc6677','#aaaaaa']);axs[2].set_ylabel('Physical mission count');axs[0].set_xticks(range(len(labels)),labels);axs[1].set_xticks(range(len(labels)),labels);fig.suptitle(f'Original profile only, n={attempted}; shorter failed run is not a performance gain');fig.tight_layout();fig.savefig(out/'formal_missions.png',dpi=160);plt.close(fig)
p=json.loads((out/'perception_comparison.json').read_text())['rows'];fig,axs=plt.subplots(1,2,figsize=(9,3.5))
for ax,dataset,total in zip(axs,['held_out','task_view'],[24,12]):
 rr=[x for x in p if x['dataset']==dataset];vals=[x['valid_3d_among_visible'] for x in rr];ax.bar([x['method'] for x in rr],vals,color=['#4477aa','#ee7733']);ax.set_ylim(0,total+2);ax.set_ylabel(f'Valid 3D / {total} visible requests');ax.set_title(dataset+' (2 layouts/missions)')
 for j,v in enumerate(vals):ax.text(j,v+.25,f'{v}/{total}',ha='center')
fig.suptitle('Paired saved frames; 3 absent task-view frames excluded from visible denominator');fig.tight_layout();fig.savefig(out/'visibility_adjusted_perception.png',dpi=160);plt.close(fig)
print(json.dumps({k:v for k,v in summary.items() if k!='trials'},indent=2))
