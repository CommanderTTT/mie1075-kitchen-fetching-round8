#!/usr/bin/env python3
"""Saved-evidence-only course tables and figures. No ROS, inference or simulation."""
import argparse,collections,csv,hashlib,json,math,os,subprocess,statistics
from pathlib import Path
R=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=R/'docs/course_report/stage4_20261027');args=p.parse_args();O=args.output.resolve();assert O.is_relative_to(R) and not O.exists(),'Use a new output folder; never overwrite evidence';O.mkdir(parents=True);(O/'tables').mkdir();(O/'figures').mkdir()
os.environ.setdefault('MPLCONFIGDIR',str(R/'log/course_report/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
inputs={}
def load(name):
 path=R/name;inputs[name]=hashlib.sha256(path.read_bytes()).hexdigest();return json.loads(path.read_text())
def table(name,rows):
 assert rows
 with (O/'tables'/name).open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
def save(fig,name):
 fig.tight_layout()
 for ext in ['png','svg','pdf']:fig.savefig(O/'figures'/(name+'.'+ext),dpi=180)
 plt.close(fig)
def wilson(k,n):
 z=1.959963984540054;den=1+z*z/n;c=(k/n+z*z/(2*n))/den;h=z*math.sqrt((k/n)*(1-k/n)/n+z*z/(4*n*n))/den;return [max(0,min(k/n,c-h)),min(1,max(k/n,c+h))]
B='docs/verification/stage4/expanded_20261026/'
ledger=load(B+'trial_ledger_v2.json');metrics=load(B+'expanded_metrics.json');stats=load(B+'statistics.json');assert len(ledger)==len(metrics)==24
physical={};audits=[]
for t in ledger:
 path=Path(t['analysis_result']);rel=str(path.relative_to(R));result=load(rel);assert inputs[rel]==t['analysis_result_sha256'];physical[t['trial_id']]=result
 assert t['source_commit']=='5d78151c5d5d7bc6f0edc88a0037519423621925'
 assert bool(result['full_end_to_end_acceptance'])==all(result['checks'].values())==(t['classification']=='success')
 audits.append({'trial_id':t['trial_id'],'classification':t['classification'],'all_checks':all(result['checks'].values()),'raw_result_sha256':inputs[rel]})
assert sum(x['all_checks'] for x in audits)==stats['successes']==12
hist=load('docs/verification/stage4/trial_ledger.json');assert len(hist)==4 and sum(x['classification']=='success' for x in hist)==1
v1=load(B+'trial_ledger.json');assert len(v1)==1 and v1[0]['infrastructure_fault'] and not v1[0]['outcome']['goal_sent']
# Derived counts are cross-checked against unchanged raw result checks.
checks=collections.Counter(k for x in physical.values() for k,v in x['checks'].items() if v)
assert checks['physical_grasp_lift_retention']==21 and checks['mission_action_success']==21
outcomes=collections.Counter(x['failure_stage'] for x in metrics);assert outcomes=={'success':12,'placement_or_tipping':5,'nonfinger_payload_contact':4,'perception':3}
rows=[{'cohort':'expanded_original','attempts':24,'strict_success':12,'strict_failure':12,'startup_faults_before_goal':0,'success_fraction':.5,'wilson95_low':wilson(12,24)[0],'wilson95_high':wilson(12,24)[1]}, {'cohort':'historical_formal_separate','attempts':4,'strict_success':1,'strict_failure':3,'startup_faults_before_goal':0,'success_fraction':.25,'wilson95_low':'','wilson95_high':''}, {'cohort':'expanded_v1_startup_only','attempts':0,'strict_success':0,'strict_failure':0,'startup_faults_before_goal':1,'success_fraction':'','wilson95_low':'','wilson95_high':''}];table('cohorts.csv',rows)
trials=[]
for t,m in zip(ledger,metrics):
 assert t['trial_id']==m['trial_id'];r=physical[t['trial_id']]
 trials.append({k:m.get(k) for k in ['trial_id','position','yaw','object','repetition','classification','failure_stage','wall_seconds','active_mission_wall_seconds_from_first_feedback','average_rtf','dock_xy_error_mm','dock_yaw_error_deg','release_tilt_deg','post_action_peak_tilt_deg','nonfinger_payload_contact_entries','container_wall_contact_entries']}|{'post_retreat_stability_sim_seconds':r['physical'].get('observed_post_action_sim_seconds'),'source_commit':t['source_commit']})
table('physical_trials.csv',trials)
cells=[]
for cell in sorted({(x['position'],x['yaw'],x['object']) for x in metrics}):
 rr=[x for x in metrics if (x['position'],x['yaw'],x['object'])==cell];assert len(rr)==3;k=sum(x['classification']=='success' for x in rr);ci=wilson(k,3);cells.append(dict(zip(['position','yaw','object'],cell))|{'n':3,'successes':k,'fraction':k/3,'wilson95_low':ci[0],'wilson95_high':ci[1]})
table('factor_cells.csv',cells)
stages=[{'criterion':k,'passed':checks[k],'denominator_attempts':24,'note':'Counts overlap; not independent experiments'} for k in ['live_rgbd_targets_accepted','physical_grasp_lift_retention','transport_retained_above_support','pickup_and_delivery_navigation_reached','corrected_delivery_dock_verified','post_release_scene_synchronized','release_retreat_stability_physical_acceptance','no_nonfinger_payload_contact_after_lift']];# A contact-free check is vacuously true in the3 trials that never lifted.
# Report actual contact exposure, not17/24 as an apparent safe-grasp rate.
stages=[dict(criterion=x['criterion'],passed=x['passed'],denominator=x['denominator_attempts'],note=x['note']) for x in stages if x['criterion']!='no_nonfinger_payload_contact_after_lift']
exposed=[x for x in physical.values() if x['checks']['physical_grasp_lift_retention']]
stages.append({'criterion':'no_nonfinger_contact_on_lifted_subset','passed':sum(x['checks']['no_nonfinger_payload_contact_after_lift'] for x in exposed),'denominator':len(exposed),'note':'3pre-grasp rejections excluded as unexposed;7/21 had physical nonfinger contact'})
table('stage_checks.csv',stages)
# Recompute all summary quantities used in the paper from frozen trial rows.
for key,field in [('mean_wall_seconds_all_valid','wall_seconds'),('mean_rtf','average_rtf')]:assert abs(statistics.mean(x[field] for x in metrics)-stats[key])<1e-9
for key,field in [('dock_xy_error_mm','dock_xy_error_mm'),('dock_yaw_error_deg','dock_yaw_error_deg'),('active_mission_rtf','active_mission_rtf')]:
 vals=[x[field] for x in metrics if x[field] is not None];assert len(vals)==stats[key]['n'] and abs(statistics.mean(vals)-stats[key]['mean'])<1e-9
perf=[]
for key,unit in [('successful_wall_seconds','wall_s_including_startup_cleanup'),('successful_active_mission_wall_seconds','wall_s_first_feedback_to_result'),('dock_xy_error_mm','mm'),('dock_yaw_error_deg','degree'),('active_mission_rtf','sim_s_per_wall_s'),('accepted_map_target_error_mm','mm_map_frame')]:
 x=stats[key];perf.append({'measure':key,'n':x['n'],'mean':x['mean'],'median':x['median'],'minimum':x['min'],'maximum':x['max'],'unit':unit})
table('performance_and_localization.csv',perf)
# Historical and task-view datasets remain separate. Common <20mm success rule is
# recomputed from saved predictions, never by modifying original labels/results.
blind=load('docs/verification/stage4/taskview_yolo_20261026/paired_test_requests.json');task=load(B+'perception/requests.json');perception=[]
for method in ['baseline','old_yolo11','new_yolo11']:
 rr=[x for x in blind if x['method']==method and x['requested_class']=='yellow_cylinder'];vv=[x for x in rr if x['visible_labeled_target']];tp=sum(x['tp'] for x in rr);fp=sum(x['fp'] for x in rr);fn=sum(x['fn'] for x in rr);ok=[x for x in vv if x['correct_target_valid_3d'] and x['position_error_mm'] is not None and x['position_error_mm']<20]
 perception.append({'dataset':'historical_frozen_test_48images_6layouts','method':method,'requests':len(rr),'visible_positive_frames':len(vv),'tp':tp,'fp':fp,'fn':fn,'precision':tp/(tp+fp) if tp+fp else None,'recall':tp/(tp+fn) if tp+fn else None,'correct_target_and_3d_under20mm':len(ok),'coverage':len(ok)/len(vv),'mean_error_mm_correct_subset':statistics.mean(x['position_error_mm'] for x in ok) if ok else None,'original_conf065_correct':sum(x['valid_with_confidence_ge_065'] for x in ok),'scope':'historically frozen test; now inspected diagnostic data; no pooling'})
for method in ['baseline','yolo11_finetuned']:
 rr=[x for x in task if x['method']==method];vv=[x for x in rr if x['gt_bbox'] is not None];tp=sum(x['tp'] for x in vv);fp=sum(x['fp'] for x in vv);fn=sum(x['fn'] for x in vv);ok=[x for x in vv if x['correct_target_and_geometry_valid'] and x['base_link_error_mm'] is not None and x['base_link_error_mm']<20];assert len(ok)==sum(x['correct_selection_and_valid_3d'] for x in vv)
 perception.append({'dataset':'posthoc_mission_views_23positive_frames','method':method,'requests':len(rr),'visible_positive_frames':len(vv),'tp':tp,'fp':fp,'fn':fn,'precision':tp/(tp+fp) if tp+fp else None,'recall':tp/(tp+fn) if tp+fn else None,'correct_target_and_3d_under20mm':len(ok),'coverage':len(ok)/len(vv),'mean_error_mm_correct_subset':statistics.mean(x['base_link_error_mm'] for x in ok) if ok else None,'original_conf065_correct':sum(x['raw_result']['confidence']>=.65 for x in ok),'scope':'posthoc fixed phase, clustered8scenarios, no absent negatives,1missing-window trial'})
table('yellow_perception_separate_cohorts.csv',perception)
# Planner audit: paired map/start/goal, recompute paths and summaries from records.
planner=load('docs/verification/stage4/planners/checked_results.json')['rows'];summary=load('docs/verification/stage4/planners/summary.json');assert len(planner)==18;pr=[]
for route in sorted({x['pair'] for x in planner}):
 a=[x for x in planner if x['pair']==route];assert len({(tuple(x['start']),tuple(x['goal'])) for x in a})==1
 for method in ['AStar','Hybrid']:
  rr=[x for x in a if x['planner']==method];success=sum(x['status']==4 and x['error_code']==0 for x in rr);valid=sum(x['independent_footprint_check']['pass'] for x in rr);length=statistics.mean(x['path_length_m'] for x in rr);ms=statistics.median(x['planning_time_ms'] for x in rr);old=next(x for x in summary if x['pair']==route and x['planner']==method);assert success==old['planning_success'] and valid==old['footprint_valid'] and abs(length-old['mean_length_m'])<1e-8 and abs(ms-old['median_planning_ms'])<1e-8
  pr.append({'route':route,'planner':method,'requests':len(rr),'returned_success':success,'footprint_valid':valid,'mean_length_m':length,'median_internal_planning_ms':ms,'median_action_wall_latency_ms':statistics.median(x['wall_latency_ms'] for x in rr),'scope':'static path planning, not physical navigation; Hybrid adds kinematic constraints'})
table('static_planners.csv',pr)
# Release angle is ground-truth diagnostic only, never a runtime threshold.
release=[x for x in metrics if x['release_tilt_deg'] is not None];assert len(release)==21;critical=math.degrees(math.atan(.03/.2));tilt=[]
for above in [False,True]:
 rr=[x for x in release if (x['release_tilt_deg']>critical)==above];tilt.append({'release_angle_group':'above_ideal_static_angle' if above else 'at_or_below_ideal_static_angle','reference_angle_deg':critical,'n':len(rr),'eventual_tipping':sum(x['failure_stage']=='placement_or_tipping' for x in rr),'strict_success':sum(x['classification']=='success' for x in rr),'note':'posthoc ground-truth association, not validated safety threshold or causal proof'})
table('release_tilt_diagnostic.csv',tilt)
fig,ax=plt.subplots(figsize=(8,4));labels=['Strict success','Tipping','Nonfinger contact only','Perception rejection'];values=[12,5,4,3];ax.barh(labels,values,color=['#287d51','#b44b42','#cf8b36','#597da7']);ax.invert_yaxis();ax.set_xlim(0,15);ax.set_xlabel('Valid task attempts (n=24)')
for i,v in enumerate(values):ax.text(v+.15,i,f'{v}/24',va='center')
ax.set_title('Mutually exclusive outcomes; all valid failures retained');save(fig,'mission_outcomes')
fig,ax=plt.subplots(figsize=(9,4));xx=np.arange(8);vals=[x['fraction'] for x in cells];err=np.array([[x['fraction']-x['wilson95_low'],x['wilson95_high']-x['fraction']] for x in cells]).T;ax.errorbar(xx,vals,yerr=err,fmt='o',capsize=5);ax.set_xticks(xx,['/'.join([x['position'],x['yaw'],x['object']]) for x in cells]);ax.set_ylim(-.05,1.05);ax.set_xlabel('Robot position / initial yaw / object placement (3 repetitions each)');ax.set_ylabel('Strict success fraction');ax.set_title('Wilson95% descriptive intervals; fixed simulator conditions');save(fig,'factor_cells')
fig,axes=plt.subplots(1,2,figsize=(10,4))
for ax,dataset,title in zip(axes,['historical_frozen_test_48images_6layouts','posthoc_mission_views_23positive_frames'],['Historical frozen test (40 visible targets)','Posthoc mission views (23 visible targets)']):
 rr=[x for x in perception if x['dataset']==dataset];ax.bar(range(len(rr)),[x['coverage'] for x in rr]);ax.set_xticks(range(len(rr)),[x['method'].replace('yolo11_finetuned','fine-tuned YOLO').replace('_',' ') for x in rr],rotation=12);ax.set_ylim(0,1.1);ax.set_title(title);ax.set_ylabel('Matched target + <20mm 3D coverage')
 for i,x in enumerate(rr):ax.text(i,x['coverage']+.02,f"{x['correct_target_and_3d_under20mm']}/{x['visible_positive_frames']}",ha='center')
save(fig,'perception_separate_cohorts')
fig,axes=plt.subplots(1,2,figsize=(10,4));routes=sorted({x['route'] for x in pr});xx=np.arange(3)
for j,method in enumerate(['AStar','Hybrid']):
 rr=[next(x for x in pr if x['route']==route and x['planner']==method) for route in routes];offset=(j-.5)*.36;axes[0].bar(xx+offset,[x['mean_length_m'] for x in rr],.35,label=method);axes[1].bar(xx+offset,[x['median_internal_planning_ms'] for x in rr],.35,label=method)
for ax in axes:ax.set_xticks(xx,[x.replace('_',' ') for x in routes],rotation=12);ax.legend()
axes[0].set_ylabel('Path length (m)');axes[1].set_ylabel('Median internal planning (ms, log)');axes[1].set_yscale('log');fig.suptitle('Static requests only; Navfn cross-kitchen footprint invalid (0/3)');save(fig,'static_planners')
fig,ax=plt.subplots(figsize=(7,4))
for status,color in [('success','#287d51'),('placement_or_tipping','#b44b42'),('nonfinger_payload_contact','#cf8b36')]:
 rr=[x for x in release if x['failure_stage']==status];ax.scatter([x['release_tilt_deg'] for x in rr],[x['post_action_peak_tilt_deg'] for x in rr],label=f'{status} (n={len(rr)})',color=color)
ax.axvline(critical,ls='--',color='gray',label='Ideal static angle 8.53 deg (diagnostic only)');ax.set_xlabel('Physical tilt at opening (degrees)');ax.set_ylabel('Peak post-action tilt (degrees)');ax.legend(fontsize=7);ax.set_title('Recorded 21 releases: association, not a runtime safety rule');save(fig,'release_tilt')
# Audit original files again after generating outputs: nothing may have changed.
assert all(hashlib.sha256((R/f).read_bytes()).hexdigest()==h for f,h in inputs.items())
refs={ref:subprocess.check_output(['git','-C',str(R),'rev-parse',ref+'^{commit}'],text=True).strip() for ref in ['HEAD','stage3-physical-success-20261024','stage3-physical-tested-20261024','stage4-evaluation-backup-20261027']}
(O/'audit.json').write_text(json.dumps({'input_sha256':inputs,'raw_counts_verified':audits,'source_commit_physical':'5d78151c5d5d7bc6f0edc88a0037519423621925','analysis_base_refs':refs,'unchanged_inputs_after_generation':True,'no_new_experiments':True,'release_tilt_diagnostic':tilt,'new_findings':'No statistical significance or causal claim; frozen and posthoc perception cohorts separate'},indent=2)+'\n')
print(O)
