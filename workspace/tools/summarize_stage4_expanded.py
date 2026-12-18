#!/usr/bin/env python3
"""Saved-evidence-only expanded cohort statistics; no control calls."""
from pathlib import Path
import json,csv,math,sys,hashlib,collections,os
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'tools'))
from stage3_evidence_time import align_packets
out=R/'docs/verification/stage4/expanded_20261026';ledger=out/'trial_ledger_v2.json';items=json.load(open(ledger)) if ledger.exists() else [];metrics=[]
def wilson(k,n):
 if not n:return None
 z=1.959963984540054;p=k/n;denom=1+z*z/n;c=(p+z*z/(2*n))/denom;h=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/denom;return [max(0,c-h),min(1,c+h)]
for item in items:
 if item['classification']=='running':continue
 cached=out/'metric_cache'/ (item['trial_id']+'.json');cached.parent.mkdir(exist_ok=True)
 if cached.exists():metrics.append(json.load(open(cached)));continue
 path=Path(item.get('analysis_result',Path(item['folder'])/'result.json'));r=json.load(open(path)) if path.exists() else {};physical=r.get('physical',{});checks=r.get('checks',{});cfg=item['config'];reason=item.get('failure_signature','');valid=not item.get('infrastructure_fault',True);stage='success' if item['classification']=='success' else ('infrastructure' if not valid else 'other')
 if valid and stage!='success':
  lower=(reason+' '+str(item.get('last_phase'))).lower()
  if 'perception' in lower:stage='perception'
  elif 'navigat' in lower or 'precision_dock' in lower or item.get('last_phase') in ['PRECISION_PICKUP','PRECISION_DOCK']:stage='navigation'
  elif not checks.get('physical_grasp_lift_retention'):stage='grasp_or_pickup'
  elif physical.get('release_opening_observed_wall') is not None and not physical.get('post_retreat_stable_upright_verified'):stage='placement_or_tipping'
  elif physical.get('post_retreat_stable_upright_verified') and not checks.get('no_nonfinger_payload_contact_after_lift'):stage='nonfinger_payload_contact'
  else:stage='placement_safety_or_retreat'
 row={'trial_id':item['trial_id'],'position':cfg['robot_condition'],'yaw':cfg['orientation_condition'],'object':cfg['object_condition'],'repetition':cfg['repetition'],'classification':item['classification'],'valid_physical_trial':valid,'failure_stage':stage,'last_phase':item.get('last_phase'),'failure_reason':reason if item['classification']!='success' else '','wall_seconds':item['wall_seconds'],'average_rtf':r.get('average_rtf'),'mission_sim_seconds':None,'physical_grasp_lift':checks.get('physical_grasp_lift_retention'),'transport_retained':checks.get('transport_retained_above_support'),'physical_release_retreat_stability':physical.get('physical_placement_verified'),'post_retreat_upright_stability':physical.get('post_retreat_stable_upright_verified'),'observed_post_action_sim_seconds':physical.get('observed_post_action_sim_seconds'),'container_wall_contact_entries':physical.get('container_wall_contact_packets_during_placement'),'nonfinger_payload_contact_entries':None,'safety_stop':any(x in reason.lower() for x in ['reject','collision','precheck','not fresh','out of bounds']),'dock_xy_error_mm':None,'dock_yaw_error_deg':None,'target_errors_mm':[],'cpu_mean_percent':r.get('cpu_percent_mean'),'rss_sum_peak_bytes':r.get('task_rss_sum_peak_bytes'),'shutdown_abnormal_exits':r.get('shutdown',{}).get('process_exit_events',[]),'source_commit':item['source_commit'],'check_results':checks}
 if item.get('session'):
  s=Path(item['session']);clock=np.array(json.load(open(s/'clock.json')));truth=align_packets(json.load(open(s/'poses_ground_truth.json')),clock);times=np.array([x['wall'] for x in truth]);fb=json.load(open(s/'feedback.json'));oc=json.load(open(s/'outcome.json'))
  if fb and oc.get('finished_sim') is not None:row['mission_sim_seconds']=oc['finished_sim']-float(np.interp(fb[0]['wall'],clock[:,0],clock[:,1]))
  for target in r.get('accepted_rgbd_targets',[]):
   if target['header']['frame_id']!='map':continue
   stamp=target['header']['stamp'];t=stamp['sec']+stamp['nanosec']*1e-9;wall=float(np.interp(t,clock[:,1],clock[:,0]));packet=truth[int(np.argmin(abs(times-wall)))];obj=next((x for x in packet['data'] if x['name']=='workpiece'),None)
   if obj:row['target_errors_mm'].append(float(np.linalg.norm(np.array([target['pose']['position'][k] for k in 'xyz'])-np.array([obj['position'][k] for k in 'xyz']))*1000))
  docks=sorted(s.glob('precision_dock_*.json'),key=lambda p:p.stat().st_mtime)
  if docks:
   dock=json.load(open(docks[-1]));samples=dock.get('samples',[])
   if samples:
    packet=truth[int(np.argmin(abs(times-samples[-1]['wall'])))];robot=next((x for x in packet['data'] if x['name']=='mobile_manipulator'),None)
    if robot:
     q=robot['orientation'];yaw=math.atan2(2*(q.get('w',1)*q.get('z',0)+q.get('x',0)*q.get('y',0)),1-2*(q.get('y',0)**2+q.get('z',0)**2));goal=dock['goal'];row['dock_xy_error_mm']=math.hypot(robot['position']['x']-goal[0],robot['position']['y']-goal[1])*1000;row['dock_yaw_error_deg']=math.degrees(abs((yaw-goal[2]+math.pi)%(2*math.pi)-math.pi))
  contacts=path.with_name(path.stem+'_nonfinger_contacts.json')
  if contacts.exists():row['nonfinger_payload_contact_entries']=len(json.load(open(contacts)))
  resources=json.load(open(s/'resources.json'));row['cpu_peak_percent']=max([x['cpu_percent'] for x in resources],default=None);row['gpu_samples']=sorted({x.get('nvidia_gpu') for x in resources if x.get('nvidia_gpu')});row['memory_peak_percent']=max([x['host_memory_percent'] for x in resources],default=None)
 cached.write_text(json.dumps(row,indent=2)+'\n');metrics.append(row)
for row in metrics:
 if row['classification']=='failed' and row.get('post_retreat_upright_stability') and (row.get('nonfinger_payload_contact_entries') or 0)>0:row['failure_stage']='nonfinger_payload_contact'
for row in metrics:
 item=next(x for x in items if x['trial_id']==row['trial_id'])
 result=json.load(open(item['analysis_result']));phys=result.get('physical',{});opening=phys.get('actual_object_at_opening',{}).get('upright_axis_abs_z');final=phys.get('minimum_upright_axis_abs_z')
 row['release_tilt_deg']=math.degrees(math.acos(min(1,max(0,abs(opening))))) if opening is not None else None
 row['post_action_peak_tilt_deg']=math.degrees(math.acos(min(1,max(0,abs(final))))) if final is not None else None
 row['observed_final_finger_aperture_mm']=1000*phys['observed_finger_aperture_m'] if phys.get('observed_finger_aperture_m') is not None else None
 if item.get('session'):
  session=Path(item['session']);feedback=json.load(open(session/'feedback.json'));oc=json.load(open(session/'outcome.json'))
  duration=oc.get('finished_wall',0)-feedback[0]['wall'] if feedback else 0
  row['active_mission_wall_seconds_from_first_feedback']=duration if duration>0 else None
  row['active_mission_rtf']=row['mission_sim_seconds']/duration if duration>0 and row['mission_sim_seconds'] is not None else None
valid=[r for r in metrics if r['valid_physical_trial']];success=[r for r in valid if r['classification']=='success'];groups=[]
for fields in [('position',),('yaw',),('object',),('position','yaw','object')]:
 for values in sorted({tuple(r[k] for k in fields) for r in valid}):
  rr=[r for r in valid if tuple(r[k] for k in fields)==values];k=sum(r['classification']=='success' for r in rr);groups.append({'factors':dict(zip(fields,values)),'n':len(rr),'successes':k,'fraction':k/len(rr),'wilson95':wilson(k,len(rr))})
(out/'expanded_metrics.json').write_text(json.dumps(metrics,indent=2)+'\n')
if metrics:
 fields=list(dict.fromkeys(k for r in metrics for k in r))
 with (out/'expanded_metrics.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');w.writeheader();w.writerows(metrics)
summary={'attempts_v2':len(items),'completed_v2':len(metrics),'valid_physical_trials':len(valid),'successes':len(success),'failures':len(valid)-len(success),'infrastructure_faults_v2':len(metrics)-len(valid),'running':sum(i['classification']=='running' for i in items),'success_fraction':len(success)/len(valid) if valid else None,'wilson95':wilson(len(success),len(valid)),'failure_stages':dict(collections.Counter(r['failure_stage'] for r in valid if r['classification']!='success')),'mean_wall_seconds_all_valid':float(np.mean([r['wall_seconds'] for r in valid])) if valid else None,'median_wall_seconds_all_valid':float(np.median([r['wall_seconds'] for r in valid])) if valid else None,'mean_rtf':float(np.mean([r['average_rtf'] for r in valid if r['average_rtf'] is not None])) if any(r['average_rtf'] is not None for r in valid) else None,'total_wall_seconds_completed_v2':sum(r['wall_seconds'] for r in metrics),'groups':groups,'historical_four_separate':{'n':4,'success':1,'fraction':.25},'caveats':['Wilson interval descriptive under independence; repetitions same simulator and fixed scenarios, not a general deployment reliability guarantee.','Durations for early failures are shorter; not a speed improvement.','Contact entries are sensor samples, not independent collisions; no all-base-collision claim.']};(out/'statistics.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps({k:v for k,v in summary.items() if k not in ['groups','caveats']},indent=2))

def stats(values):
 values=[v for v in values if v is not None]
 return {'n':len(values),'mean':float(np.mean(values)) if values else None,'median':float(np.median(values)) if values else None,'min':min(values) if values else None,'max':max(values) if values else None}
summary.update({'successful_wall_seconds':stats([r['wall_seconds'] for r in success]),'rtf':stats([r['average_rtf'] for r in valid]),'dock_xy_error_mm':stats([r['dock_xy_error_mm'] for r in valid]),'dock_yaw_error_deg':stats([r['dock_yaw_error_deg'] for r in valid]),'accepted_map_target_error_mm':stats([e for r in valid for e in r['target_errors_mm']]),'cpu_mean_percent_across_trials':stats([r['cpu_mean_percent'] for r in valid]),'peak_task_rss_bytes':max([r['rss_sum_peak_bytes'] or 0 for r in valid],default=0),'trials_with_payload_wall_contact':sum((r['container_wall_contact_entries'] or 0)>0 for r in valid),'trials_with_nonfinger_payload_contact':sum((r['nonfinger_payload_contact_entries'] or 0)>0 for r in valid),'safety_stop_trials':sum(r['safety_stop'] for r in valid),'physical_placement_and_stability_trials':sum(bool(r['physical_release_retreat_stability']) for r in valid)})
(out/'statistics.json').write_text(json.dumps(summary,indent=2)+'\n')
summary['successful_mission_sim_seconds_from_first_feedback']=stats([r['mission_sim_seconds'] for r in success])
summary['median_trial_average_rtf']=stats([r['average_rtf'] for r in valid])['median']
summary['host_memory_percent_peak']=max([r.get('memory_peak_percent') or 0 for r in valid],default=0)
summary['gpu_reported_unique_samples']=sorted({x for r in valid for x in r.get('gpu_samples',[])})
summary['live_crash_trials']=sum(not json.load(open(next(x['analysis_result'] for x in items if x['trial_id']==r['trial_id'])))['checks']['no_active_process_crash'] for r in valid)
summary['shutdown_moveit_sigsegv_trials']=sum(any(x.get('returncode')==-11 and x.get('name','').startswith('move_group') for x in r['shutdown_abnormal_exits']) for r in valid)
summary['intentional_gazebo_sigterm_trials']=sum(any(x.get('returncode')==-15 and x.get('name','').startswith('gazebo') for x in r['shutdown_abnormal_exits']) for r in valid)
(out/'statistics.json').write_text(json.dumps(summary,indent=2)+'\n')

summary['active_mission_rtf']=stats([r['active_mission_rtf'] for r in valid]);summary['successful_active_mission_wall_seconds']=stats([r['active_mission_wall_seconds_from_first_feedback'] for r in success]);(out/'statistics.json').write_text(json.dumps(summary,indent=2)+'\n')
