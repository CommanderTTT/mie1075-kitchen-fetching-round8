#!/usr/bin/env python3
"""Saved-evidence-only Stage4 report tables and plots. Never controls simulation."""
import json,csv,math,sys,hashlib,os
from pathlib import Path
import numpy as np,cv2,yaml
os.environ.setdefault('MPLCONFIGDIR',str(Path(__file__).resolve().parents[1]/'log/stage4/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from stage3_evidence_time import align_packets
ROOT=Path(__file__).resolve().parents[1];out=ROOT/'docs/verification/stage4';plots=out/'plots';plots.mkdir(exist_ok=True)
ledger=json.loads((out/'trial_ledger.json').read_text()) if (out/'trial_ledger.json').exists() else [];metrics=[]
for item in ledger:
 folder=Path(item['folder']);s=Path(item['session']) if item.get('session') else None
 result_path=Path(item.get('analysis_result',folder/'result.json'))
 if item['classification'] in ['success','failed'] and (not result_path.exists() or not result_path.stat().st_size):raise RuntimeError('Missing saved analysis: reanalyze raw data into a new directory before reporting '+item['trial_id'])
 if item.get('analysis_result_sha256') and hashlib.sha256(result_path.read_bytes()).hexdigest()!=item['analysis_result_sha256']:raise RuntimeError('Analysis hash mismatch: '+item['trial_id'])
 r=json.loads(result_path.read_text()) if result_path.exists() and result_path.stat().st_size else {};physical=r.get('physical',{});scenario=item['config'];record={'trial_id':item['trial_id'],'method':scenario['method'],'robot':scenario['robot_condition'],'object':scenario['object_condition'],'classification':item['classification'],'last_phase':item.get('last_phase'),'failure':item.get('failure_signature') if item['classification']!='success' else '', 'wall_seconds':item.get('wall_seconds'),'average_rtf':r.get('average_rtf'),'mission_sim_seconds':None,'post_action_observed_sim_seconds':physical.get('observed_post_action_sim_seconds'),'upright_stability_pass':physical.get('post_retreat_stable_upright_verified'),'physical_grasp_lift':r.get('checks',{}).get('physical_grasp_lift_retention'),'physical_release_retreat_stability':physical.get('physical_placement_verified'),'nonfinger_contacts':None,'container_wall_contacts':physical.get('container_wall_contact_packets_during_placement'),'delivery_dock_xy_error_mm':None,'delivery_dock_yaw_error_deg':None,'accepted_target_errors_mm':[],'shutdown_abnormal_exits':r.get('shutdown',{}).get('process_exit_events',[]),'source_commit':item['source_commit']}
 if s and (s/'clock.json').exists() and (s/'poses_ground_truth.json').exists():
  clock=np.array(json.load(open(s/'clock.json')));truth=align_packets(json.load(open(s/'poses_ground_truth.json')),clock);times=np.array([x['wall'] for x in truth]);feedback=json.load(open(s/'feedback.json')) if (s/'feedback.json').exists() else [];outcome=json.load(open(s/'outcome.json')) if (s/'outcome.json').exists() else {}
  if outcome.get('finished_sim') is not None and feedback:record['mission_sim_seconds']=outcome['finished_sim']-float(np.interp(feedback[0]['wall'],clock[:,0],clock[:,1]))
  targets=json.load(open(s/'accepted_targets.json')) if (s/'accepted_targets.json').exists() else []
  for target in targets:
   if target['header']['frame_id']!='map':continue
   stamp=target['header']['stamp'];t=stamp['sec']+stamp['nanosec']*1e-9;wall=float(np.interp(t,clock[:,1],clock[:,0]));packet=truth[int(np.argmin(abs(times-wall)))];obj=next((x for x in packet['data'] if x['name']=='workpiece'),None)
   if obj:record['accepted_target_errors_mm'].append(float(np.linalg.norm(np.array([target['pose']['position'][k] for k in 'xyz'])-np.array([obj['position'][k] for k in 'xyz']))*1000))
  docks=sorted(s.glob('precision_dock_*.json'),key=lambda p:p.stat().st_mtime)
  if docks:
   dock=json.load(open(docks[-1]));samples=dock.get('samples',[])
   if samples:
    wall=samples[-1]['wall'];packet=truth[int(np.argmin(abs(times-wall)))];robot=next((x for x in packet['data'] if x['name']=='mobile_manipulator'),None)
    if robot:
     q=robot['orientation'];yaw=math.atan2(2*(q.get('w',1)*q.get('z',0)+q.get('x',0)*q.get('y',0)),1-2*(q.get('y',0)**2+q.get('z',0)**2));goal=dock['goal'];record['delivery_dock_xy_error_mm']=math.hypot(robot['position']['x']-goal[0],robot['position']['y']-goal[1])*1000;record['delivery_dock_yaw_error_deg']=math.degrees(abs((yaw-goal[2]+math.pi)%(2*math.pi)-math.pi))
  nonfinger=result_path.with_name(result_path.stem+'_nonfinger_contacts.json')
  if nonfinger.exists() and nonfinger.stat().st_size:record['nonfinger_contacts']=len(json.load(open(nonfinger)))
 metrics.append(record)
# Independent measured physical tilt: retained as evaluation, never runtime control.
fig,axs=plt.subplots(1,2,figsize=(11,4))
for i,item in enumerate(ledger):
 datafile=out/'trials'/item['trial_id']/'alignment_sampled.csv'
 if not datafile.exists():continue
 data=list(csv.DictReader(datafile.open()));nav=[float(x['sim']) for x in data if x['step']=='NAVIGATE_TO_PLACE'];offset=nav[0] if nav else 0.
 transport=[x for x in data if x['step'] in ['NAVIGATE_TO_PLACE','PRECISION_DOCK']]
 axs[0].plot([float(x['sim'])-offset for x in transport],[float(x['tilt_deg']) for x in transport],label=f"pilot{i+1}: "+item['classification'])
 result_path=Path(item.get('analysis_result',Path(item['folder'])/'result.json'))
 if result_path.exists() and result_path.stat().st_size:
  r=json.load(open(result_path));opening=r.get('physical',{}).get('release_opening_observed_wall');session=Path(item['session']);clock=np.array(json.load(open(session/'clock.json')))
  if opening is not None:
   t=float(np.interp(opening,clock[:,0],clock[:,1]));near=[x for x in data if t-2<=float(x['sim'])<=t+15];axs[1].plot([float(x['sim'])-t for x in near],[float(x['tilt_deg']) for x in near],label=f'pilot{i+1}')
axs[0].set_xlabel('Simulation seconds relative to transport start');axs[1].set_xlabel('Simulation seconds relative to opening');axs[0].set_ylabel('Physical cylinder tilt (deg), transport/docking');axs[1].set_ylabel('Physical cylinder tilt (deg), transport/docking');axs[1].axhline(5,color='grey',linestyle='--',label='upright criterion5deg');axs[1].axhline(np.degrees(np.arctan(.03/.2)),color='red',linestyle=':',label='quasistatic rim tipping angle')
for ax in axs:ax.legend(fontsize=8);ax.grid(alpha=.2)
fig.suptitle('Sampled physics traces: transport/docking (left), release (right); full phase maxima in JSON');fig.tight_layout();fig.savefig(plots/'physical_tilt_comparison.png',dpi=160);plt.close(fig)
(out/'trial_metrics.json').write_text(json.dumps(metrics,indent=2)+'\n')
if metrics:
 with (out/'trial_metrics.csv').open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(metrics[0]),lineterminator='\n');w.writeheader();w.writerows(metrics)
summary={'physical_trials':len(ledger),'counts':{k:sum(x['classification']==k for x in ledger) for k in ['success','failed','incomplete','running','invalid']},'new_stage4_results_only':True,'historical_stage3_success_not_counted':True,'limitations':['Small controlled simulator sample, one trial per factorial cell unless explicitly repeated.','Camera benchmark reuses 2 original held-out static arrangements.','Object contact sensors do not establish absence of all mobile-base/environment collisions.','Shutdown-only signals are recorded separately from active mission checks.']}
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
# Paired detector plot: coverage and conditional error, no invented uncertainty bars.
prov=out/'perception/provenance.json'
if prov.exists():
 d=json.load(open(prov))['summary'];fig,axs=plt.subplots(1,3,figsize=(11,3.5));names=['baseline','yolo11'];axs[0].bar(names,[d[k]['valid'] for k in names],color=['#4477aa','#ee7733']);axs[0].set_ylim(0,26);axs[0].set_ylabel('Valid localizations / 24 requests');axs[1].bar(names,[d[k]['mean_position_error_mm_on_valid'] for k in names]);axs[1].set_ylabel('Mean error on valid subset (mm)');axs[2].bar(names,[d[k]['median_latency_ms'] for k in names]);axs[2].set_ylabel('Median detector + geometry latency (ms)');fig.suptitle('Same 8 saved images, 2 held-out arrangements; not independent new scenes');fig.tight_layout();fig.savefig(plots/'perception_comparison.png',dpi=160);plt.close(fig)
p=out/'planners/summary.json'
if p.exists():
 rows=json.load(open(p));fig,axs=plt.subplots(1,2,figsize=(10,4));pairs=sorted({r['pair'] for r in rows});x=np.arange(len(pairs))
 for i,planner in enumerate(['AStar','Hybrid']):
  rr=[next(r for r in rows if r['planner']==planner and r['pair']==pair) for pair in pairs];axs[0].bar(x+i*.35,[r['mean_length_m'] for r in rr],width=.35,label=planner);axs[1].bar(x+i*.35,[r['median_planning_ms'] for r in rr],width=.35,label=planner)
 for ax in axs:ax.set_xticks(x+.175,pairs,rotation=15);ax.legend()
 axs[0].set_ylabel('Returned path length (m)');axs[1].set_ylabel('Median internal planning time (ms), n=3');fig.suptitle('Actual Nav2 static planning; AStar cross-kitchen paths FAIL footprint audit');fig.tight_layout();fig.savefig(plots/'planner_comparison.png',dpi=160);plt.close(fig)
 d=json.load(open(out/'planners/checked_results.json'));mp=ROOT/'src/mobile_manipulator_gazebo/config/kitchen_stage1.yaml';cfg=yaml.safe_load(mp.read_text());im=cv2.imread(str(mp.parent/cfg['image']),0);res=cfg['resolution'];ox,oy=cfg['origin'][:2];fig,ax=plt.subplots(figsize=(9,7));ax.imshow(im,cmap='gray',origin='upper',extent=[ox,ox+im.shape[1]*res,oy,oy+im.shape[0]*res],vmin=0,vmax=255)
 for r in d['rows']:
  if r['repetition']!=1 or r['pair']!='cross_kitchen':continue
  xy=np.array(r['path_xy']);ax.plot(xy[:,0],xy[:,1],label=r['planner']+(' (footprint invalid)' if not r['independent_footprint_check']['pass'] else ' (footprint passes)'))
 ax.legend();ax.set_xlabel('map x (m)');ax.set_ylabel('map y (m)');ax.set_title('Same kitchen map, start and goal; robot footprint 1.01 x 0.72 m');fig.tight_layout();fig.savefig(plots/'planner_paths.png',dpi=160);plt.close(fig)
print(json.dumps(summary,indent=2))
