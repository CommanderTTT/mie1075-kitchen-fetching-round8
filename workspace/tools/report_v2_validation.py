#!/usr/bin/env python3
"""Saved-data-only v2 validation tables/plots; never sends ROS commands."""
import json,csv,statistics,collections,hashlib,os
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/v2_validation_20261027';ledger=json.load(open(D/'trials.json'));metrics=json.load(open(D/'metrics.json'));index={x['id']:x for x in ledger};out=[];selected=[];phase_rows=[];cpus=[]
for m in metrics:
 t=index[m['id']];s=Path(m['session']);f=Path(t['folder']);phys=m.get('full_verification',{}).get('physical',m.get('focused_release_verification',{}));grasp=m.get('grasp',{});full=m.get('full_verification',{});abort=f/'setup_abort.json';passed=bool(full.get('full_end_to_end_acceptance')) if t['kind']=='mission' else bool(phys.get('focused_physical_acceptance')) if t['kind']=='release' else bool(m.get('action_success') and grasp.get('physical_lift_and_retreat_verified') and grasp.get('final_both_finger_contact') and not m.get('nonfinger_payload_pairs_any_phase'))
 status='INFRASTRUCTURE_ABORT' if abort.exists() else 'PASS' if passed else 'FAIL'
 sr=m.get('resources',{});ages=m.get('internal_arm_age_sim_ms',{});row=dict(id=m['id'],kind=t['kind'],profile=t['profile'],analytic_laser=t.get('analytic_laser',False),source_commit=t['source_commit'],binary_sha=t['orchestrator_binary_sha256'],docking_sha=t['docking_module']['sha256'],tree_sha=t['behavior_tree_sha256'],status=status,wrapper_wall_s=t['wall_seconds'],driver_wall_s=m['driver_cleanup']['wall_seconds_including_cleanup'],observed_rtf=m.get('rtf_observation'),active_rtf=m.get('active_rtf'),median_active_rtf=m.get('active_rtf_1wallsecond_windows',{}).get('median'),post_retreat_observation_sim_s=phys.get('observed_post_action_sim_seconds'),upright_stability_pass=phys.get('post_retreat_stable_upright_verified'),arm_age_median_ms=ages.get('median'),arm_age_p95_ms=ages.get('p95'),arm_age_max_ms=ages.get('max'),dds_dispatch_p95_ms=m.get('dds_received_to_callback_wall_ms',{}).get('p95'),accepted_frame_processing_median_ms=m.get('accepted_frame_processing_ms',{}).get('median'),callback_to_cache_p95_ms=m.get('callback_to_cache_wall_ms',{}).get('p95'),tf_wait_max_ms=m.get('timestamped_tf_wait_wall_ms',{}).get('max'),transport_peak_tilt_deg=m.get('phase_tilt_degrees',{}).get('NAVIGATE_TO_PLACE',{}).get('max'),global_cpu_active_mean_percent=sr.get('cpu_active_percent',{}).get('mean'),task_sum_rss_peak_GiB=sr.get('task_rss_peak_bytes',0)/2**30,gpu_global_median_percent=sr.get('gpu_active_global_util_percent',{}).get('median'),gpu_global_peak_MiB=sr.get('gpu_active_global_memory_MiB',{}).get('max'))
 if 'action_result' in m and isinstance(m['action_result'],dict):row['failure_reason']=m['action_result'].get('result',{}).get('failure_reason','')
 else:row['failure_reason']=''
 if abort.exists():row['failure_reason']=json.load(open(abort))['reason']
 feedback=json.load(open(s/'feedback.json'));end=t.get('outcome',{}).get('finished_wall') if isinstance(t.get('outcome'),dict) else None
 if feedback and end:
  first=feedback[0]['wall'];phase_starts=[(x['wall'],x['msg']['current_step']) for x in feedback];groups=[]
  for at,phase in phase_starts:
   if not groups or phase!=groups[-1][1]:groups.append((at,phase))
  for k,(at,phase) in enumerate(groups):phase_rows.append({'id':m['id'],'phase':phase,'wall_seconds':max(0,(groups[k+1][0] if k+1<len(groups) else end)-at)})
  p=f/'process_profile.json'
  if p.exists():
   samples=[v for v in json.load(open(p))['samples'] if first<=v['wall']<=end and v.get('per_cpu_percent')]
   if samples:
    v=np.array([x['per_cpu_percent'] for x in samples]);cpus.append({'id':m['id'],'per_cpu_mean_percent':v.mean(0).tolist(),'maximum_core_sample_percent':float(v.max()),'available_ram_min_GiB':min(x['memory']['available'] for x in samples)/2**30,'swap_used_peak_bytes':max(x['swap']['used'] for x in samples)})
 txt=(s/'startup.log').read_text(errors='replace');row['nav_collision_ahead_warnings']=txt.count('detected collision ahead');row['nav_controller_abort_messages']=txt.count('[follow_path] [ActionServer] Aborting handle');row['active_stale_arm_rejections']=txt.count('arm state not fresh');row['missing_resource_error_lines']=sum(any(k in line.lower() for k in ['unable to find uri','unable to load mesh','failed to load material']) for line in txt.splitlines())
 ready=s/'evaluation_readiness.json';res=json.load(open(s/'resources.json'))
 row['ready_from_first_resource_sample_wall_s']=json.load(open(ready))['wall']-res[0]['wall'] if ready.exists() and res else None
 signals=json.load(open(s/'shutdown_signals.json')).get('signals',[]);exits=[json.loads(v) for v in (s/'process_events.jsonl').read_text().splitlines() if json.loads(v).get('kind')=='exit'] if (s/'process_events.jsonl').exists() else [];cut=min([v['wall'] for v in signals],default=float('inf'));row['shutdown_sigsegv_count']=sum(v.get('returncode')==-11 and v['wall']>=cut for v in exits);row['active_abnormal_exit_count']=sum(v.get('returncode') not in [0,None] and v['wall']<cut for v in exits);row['shutdown_signals_to_last_exit_s']=max([v['wall'] for v in exits],default=cut)-cut if signals else None
 renderer=s/'runtime_log_copies/rendering/ogre2.log';row['gazebo_renderer']=([line.strip() for line in renderer.read_text(errors='replace').splitlines() if 'GL_RENDERER' in line] or ['UNRECORDED'])[-1] if renderer.exists() else 'UNRECORDED'
 out.append(row)
 if t['kind']=='mission':
  raw=f/'result.json';j=json.load(open(raw));compact={k:v for k,v in j.items() if k not in ['grasp','delivery_dock','accepted_rgbd_targets']};compact['raw_result']={'path':str(raw),'sha256':hashlib.sha256(raw.read_bytes()).hexdigest()};dock=j.get('delivery_dock');compact['delivery_dock']={k:v for k,v in dock.items() if k not in ['samples','state_trace']} if dock else None;(D/(m['id']+'_selected.json')).write_text(json.dumps(compact,indent=2)+'\n');selected.append(compact)
fields=list(dict.fromkeys(k for row in out for k in row))
with (D/'comparison.csv').open('w') as stream:
 writer=csv.DictWriter(stream,fieldnames=fields,lineterminator='\n');writer.writeheader();writer.writerows(out)
with (D/'phase_durations.csv').open('w') as stream:
 writer=csv.DictWriter(stream,fieldnames=['id','phase','wall_seconds'],lineterminator='\n');writer.writeheader();writer.writerows(phase_rows)
(D/'logical_cpu_summary.json').write_text(json.dumps(cpus,indent=2)+'\n');pairs=[]
for label,original,fast in [('B finite','M02_original_matched_withdraw900','M01_v2_openview_withdraw900'),('B analytic','M04_original_analytic_matched','M03_v2_analytic_withdraw900'),('A analytic','M06_original_analytic_objectA','M05_v2_analytic_objectA')]:
 d={v['id']:v for v in out}
 if original in d and fast in d:
  a,b=d[original],d[fast];good=a['status']==b['status']=='PASS';pairs.append({'case':label,'original_id':original,'v2_id':fast,'same_binary':a['binary_sha']==b['binary_sha'],'same_docking_module':a['docking_sha']==b['docking_sha'],'same_tree':a['tree_sha']==b['tree_sha'],'both_strict_success':good,'original_wall_s':a['wrapper_wall_s'],'v2_wall_s':b['wrapper_wall_s'],'wall_reduction_fraction_success_pair_only':1-b['wrapper_wall_s']/a['wrapper_wall_s'] if good else None,'original_active_rtf':a['active_rtf'],'v2_active_rtf':b['active_rtf']})
cohorts=[]
for analytic in [False,True]:
 for profile in ['original','v2']:
  a=[v for v in out if v['kind']=='mission' and v['analytic_laser']==analytic and v['profile']==profile];n=len(a);s=sum(v['status']=='PASS' for v in a)
  if n:
   z=1.95996398454;den=1+z*z/n;center=(s/n+z*z/(2*n))/den;half=z*np.sqrt(s/n*(1-s/n)/n+z*z/(4*n*n))/den;cohorts.append({'analytic':analytic,'profile':profile,'n':n,'strict_successes':s,'wilson95_descriptive_only':[max(0,center-half),min(1,center+half)]})
summary={'attempts':len(out),'full_missions':sum(v['kind']=='mission' for v in out),'targeted_starts':sum(v['kind']!='mission' for v in out),'statuses':dict(collections.Counter(v['status'] for v in out)),'cohorts':cohorts,'matched_pairs':pairs,'historical_frozen24':'unchanged, separate12/24; not pooled','raw_pointers':'trials.json','cpu_scope':'logical CPU OS percentages; process values use one core=100%; RSS sum double-counts shared pages; NVIDIA GPU metrics global/coarse','full_source_physics_default_preserved':all(json.load(open(D/'final_integrity.json'))['checks'].get(k,False) for k in ['all_matched_pair_invariants','original_scene_robot_nav_moveit_sources_unchanged']) if (D/'final_integrity.json').exists() else False};(D/'statistics.json').write_text(json.dumps(summary,indent=2)+'\n')
os.environ.setdefault('MPLCONFIGDIR',str(R/'log/stage4/v2_validation_20261027/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
if pairs:
 fig,ax=plt.subplots(figsize=(8,4),layout='constrained');x=np.arange(len(pairs));ax.bar(x-.18,[v['original_wall_s'] for v in pairs],.36,label='Original');ax.bar(x+.18,[v['v2_wall_s'] for v in pairs],.36,label='v2');ax.set_xticks(x,[v['case']+(' (failed pair)' if not v['both_strict_success'] else '') for v in pairs]);ax.set_ylabel('Complete runner wall seconds')
 for i,pair in enumerate(pairs):
  for shift,id in [(-.18,pair['original_id']),(.18,pair['v2_id'])]:
   trial=next(v for v in out if v['id']==id)
   if trial['status']!='PASS':ax.text(i+shift,trial['wrapper_wall_s']+3,'FAIL',color='red',ha='center',fontsize=9)
 ax.legend();ax.set_title('Matched source / tree pairs; one observation per cell');fig.savefig(D/'paired_runtime.png',dpi=160);plt.close(fig)
if cpus:
 fig,ax=plt.subplots(figsize=(10,max(3,.4*len(cpus))),layout='constrained');image=ax.imshow([v['per_cpu_mean_percent'] for v in cpus],vmin=0,vmax=100,aspect='auto',cmap='viridis');ax.set_yticks(range(len(cpus)),[v['id'] for v in cpus],fontsize=8);ax.set_xlabel('Logical CPU');fig.colorbar(image,ax=ax,label='Active mean utilisation %');fig.savefig(D/'logical_cpu.png',dpi=160);plt.close(fig)
print(json.dumps(summary,indent=2))
