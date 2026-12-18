#!/usr/bin/env python3
"""Saved-data-only overnight ledger metrics, same physical checks as baseline."""
import json,math,statistics,collections,bisect,hashlib,re,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from analyze_grasp_stage3 import analyze
from stage3_evidence_time import align_packets
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/v2_validation_20261027';rows=json.load(open(D/'trials.json'));result=[]
def summary(x):
 x=[v for v in x if v is not None and np.isfinite(v)]
 return {'n':len(x),'median':float(np.median(x)) if x else None,'p95':float(np.percentile(x,95)) if x else None,'max':max(x) if x else None,'min':min(x) if x else None,'mean':float(np.mean(x)) if x else None}
for item in rows:
 if item['status']!='finished':continue
 session=Path(item['session']) if item.get('session') else Path(json.load(open(Path(item['folder'])/'session.json'))['session']);load=lambda n:json.load(open(session/(n+'.json')));clock=np.array(load('clock')).reshape((-1,2)) if (session/'clock.json').exists() else np.empty((0,2));row={k:item[k] for k in ['id','kind','profile','source_commit','requested_rtf','wall_seconds']};row['session']=str(session);row['goal_sent']=item.get('outcome',{}).get('goal_sent') if isinstance(item.get('outcome'),dict) else False;row['configuration_aborted']=(Path(item['folder'])/'setup_abort.json').exists();row['driver_cleanup']=load('result');row['rtf_observation']=float(np.diff(clock[[0,-1],1])[0]/np.diff(clock[[0,-1],0])[0]) if len(clock)>1 else None
 if len(clock)<2:
  row.update(analysis_status='NO_SIMULATION_CLOCK_SETUP_ABORT',physical_acceptance=False)
  (Path(item['folder'])/'summary.json').write_text(json.dumps(row,indent=2)+'\n');result.append(row);continue
 if item['kind']=='static':
  profile=load('performance_profile');row.update(steady_rtf=profile['average_rtf'],native_rates=profile.get('native_sensor_measurement'),physical_acceptance=False,static_only=True)
  # Achieved throughput from source clock over fixed wall windows, not /stats instantaneous RTF.
  pc=np.asarray(profile['clock'],dtype=float); start=profile['resources'][0]['wall']; lo=start+profile['warmup_wall']; hi=min(start+profile['duration_wall'],pc[-1,0]); bins=np.arange(max(lo,pc[0,0]),hi-1,1.)
  row['steady_rtf_1wallsecond_windows']=summary(np.interp(bins+1,pc[:,0],pc[:,1])-np.interp(bins,pc[:,0],pc[:,1]))
  ss=[v for v in profile['stats'] if lo<=v['wall']<=hi]
  def stamp(v):return int(v.get('sec',0))+int(v.get('nsec',0))*1e-9
  row['steady_gazebo_source_rtf']=(stamp(ss[-1]['msg']['sim_time'])-stamp(ss[0]['msg']['sim_time']))/(ss[-1]['wall']-ss[0]['wall']) if len(ss)>1 else None
 else:
  try:row['grasp']=analyze(session);row['grasp']['legacy_regex_test_mode']=row['grasp']['test_mode'];row['grasp']['test_mode']=item['tree'];row['grasp']['mode_provenance']='explicit ledger tree and installed SHA; old parser only recognizes stage3_* names'
  except Exception as e:row['analysis_error']=repr(e)
  feedback=load('feedback');ft=[x['wall'] for x in feedback];truth=align_packets(load('poses_ground_truth'),clock);tilts=collections.defaultdict(list);centerheight=collections.defaultdict(list)
  for packet in truth:
   obj=next((p for p in packet['data'] if p['name']=='workpiece'),None)
   if not obj:continue
   i=bisect.bisect_right(ft,packet['wall'])-1;phase=feedback[i]['msg']['current_step'] if i>=0 else 'STARTUP';q=obj.get('orientation',{});axis=abs(1-2*(q.get('x',0)**2+q.get('y',0)**2));tilts[phase].append(math.degrees(math.acos(np.clip(axis,0,1))));centerheight[phase].append(obj['position']['z'])
  row['phase_tilt_degrees']={k:summary(v) for k,v in tilts.items()};row['phase_center_z_m']={k:summary(v) for k,v in centerheight.items()};outcome=load('outcome');row['action_result']=outcome.get('result');row['action_success']=bool(isinstance(outcome.get('result'),dict) and outcome['result'].get('result',{}).get('success'))
  if feedback and outcome.get('finished_wall') is not None:
   first=feedback[0]['wall'];end=outcome['finished_wall'];row['active_wall_seconds']=end-first;row['active_sim_seconds']=float(np.interp(end,clock[:,0],clock[:,1])-np.interp(first,clock[:,0],clock[:,1]));row['active_rtf']=row['active_sim_seconds']/row['active_wall_seconds']
  ages=[];check_max_ages=[];cache=[];dds=[];dispatch=[];wait=[];checks=0;regressions=0;clock_offsets=[]
  for f in list(session.glob('precision_pickup_*.json'))+list(session.glob('precision_dock_*.json')):
   d=json.load(open(f));regressions=max(regressions,d.get('state_counts',{}).get('regressions',0))
   for x in d.get('state_trace',[]):
    if x['kind']=='check':
     checks+=1
     if x['joints']:check_max_ages.append(max(v['age_sim']*1000 for v in x['joints'].values()))
     for v in x['joints'].values():ages.append(v['age_sim']*1000)
    elif x['kind']=='callback':
     cache.append((x['cache_wall']-x['callback_wall'])*1000)
     if x.get('dds_source_unix_ns') and x.get('dds_received_unix_ns'):dds.append((x['dds_received_unix_ns']-x['dds_source_unix_ns'])*1e-6)
     if x.get('dds_received_unix_ns'):dispatch.append((x['callback_unix_ns']-x['dds_received_unix_ns'])*1e-6)
     clock_offsets.append(x['callback_unix_ns']*1e-9-x['callback_wall'])
    elif x['kind']=='tf_wait':wait.append(x['elapsed_wall']*1000)
  row.update(per_check_max_arm_age_sim_ms=summary(check_max_ages),internal_arm_age_sim_ms=summary(ages),callback_to_cache_wall_ms=summary(cache),dds_source_to_received_wall_ms=summary(dds),dds_received_to_callback_wall_ms=summary(dispatch),timestamped_tf_wait_wall_ms=summary(wait),internal_check_records=checks,arm_timestamp_regressive_callbacks=regressions,unix_monotonic_offset_range_seconds=float(np.ptp(clock_offsets)) if clock_offsets else None)
  if (session/'native_sensor_rates.json').exists():row['native_rates']=load('native_sensor_rates')
  if item['kind']=='mission' and (Path(item['folder'])/'result.json').exists():
   vp=Path(item['folder'])/'result.json';full=json.load(open(vp));row['full_verification']={k:v for k,v in full.items() if k not in ['grasp','delivery_dock','accepted_rgbd_targets','gui_audit_samples']};dock=full.get('delivery_dock')
   if dock:row['full_verification']['delivery_dock']={k:v for k,v in dock.items() if k not in ['state_trace','samples']}
   row['full_verification']['raw_verification']={'path':str(vp),'sha256':hashlib.sha256(vp.read_bytes()).hexdigest(),'full_trace_preserved':True}
 # Match processing latency to actually accepted source timestamps, not all empty views.
 if (session/'accepted_targets.json').exists() and (session/'perception.json').exists():
  st=lambda h:(h.get('sec'),h.get('nanosec'))
  accepted_stamps={st(x['header']['stamp']) for x in load('accepted_targets')}
  row['accepted_frame_processing_ms']=summary([x.get('latency_ms') for x in load('perception') if x.get('success') and st(x.get('observation_stamp',{})) in accepted_stamps])
 # Additional audit fields; never alter original full-mission criteria.
 if item['kind']!='static':
  pairs=row.get('grasp',{}).get('collision_pairs',[]);row['nonfinger_payload_pairs_any_phase']=[x for x in pairs if 'workpiece' in ' '.join(x) and 'mobile_manipulator::' in ' '.join(x) and 'finger_left::' not in ' '.join(x) and 'finger_right::' not in ' '.join(x)]
  if row.get('active_wall_seconds',0)>1:
   bins=np.arange(first,end-1,1.);row['active_rtf_1wallsecond_windows']=summary(np.interp(bins+1,clock[:,0],clock[:,1])-np.interp(bins,clock[:,0],clock[:,1]))
  if item['kind']=='transport':row['targeted_transport_gate']=bool(row.get('action_success') and row.get('grasp',{}).get('physical_lift_and_retreat_verified') and row.get('grasp',{}).get('final_both_finger_contact') and not row['nonfinger_payload_pairs_any_phase'] and any(json.load(open(f)).get('success') for f in session.glob('precision_dock_*.json')))
  if item['kind']=='release' and (Path(item['folder'])/'physical_headless.json').exists():row['focused_release_verification']=json.load(open(Path(item['folder'])/'physical_headless.json'))
  if row.get('action_success') and item['kind'] in ['mission','release','transport']:
   actual=load('controller_states')[-1]['msg'];target_name='stage3_transport' if item['kind']=='transport' else 'stowed';srdf=ET.parse(R/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');target={x.get('name'):float(x.get('value')) for x in srdf.find(f"group_state[@name='{target_name}']")};values=dict(zip(actual['joint_names'],actual['feedback']['positions']));row['final_arm_feedback']={'target':target_name,'positions':values,'maximum_absolute_target_error_rad':max(abs(values[k]-v) for k,v in target.items()),'maximum_absolute_velocity_rad_s':max(abs(v) for v in actual['feedback']['velocities'])}
 resources=load('resources') if (session/'resources.json').exists() else []
 if resources:
  active=[x for x in resources if item['kind']=='static' or (row.get('active_wall_seconds') and first<=x['wall']<=end)];gpu=[]
  for x in active:
   nums=re.findall(r'\d+(?:\.\d+)?',x.get('nvidia_gpu',''))
   if len(nums)>=2:gpu.append([float(nums[0]),float(nums[1])])
  row['resources']={'scope':'WSL host CPU; task sum RSS double-counts shared pages; NVIDIA GPU samples are GLOBAL, not process-exclusive','cpu_active_percent':summary([x['cpu_percent'] for x in active]),'task_rss_peak_bytes':max(x['task_sum_rss_bytes'] for x in resources),'host_memory_peak_percent':max(x['host_memory_percent'] for x in resources),'gpu_active_global_util_percent':summary([x[0] for x in gpu]),'gpu_active_global_memory_MiB':summary([x[1] for x in gpu])}
 if (session/'clock_relay_stats.json').exists():row['clock_relay']=load('clock_relay_stats')
 if len(clock)>1:row['clock_increment_sim_ms']=summary(np.diff(clock[:,1])*1000)
 if (session/'physics_profile.jsonl').exists():row['physics_update_wall_us']=summary([json.loads(x)['mean_update_wall_us'] for x in (session/'physics_profile.jsonl').read_text().splitlines()])
 (Path(item['folder'])/'summary.json').write_text(json.dumps(row,indent=2)+'\n');result.append(row)
(D/'metrics.json').write_text(json.dumps(result,indent=2)+'\n');print([(x['id'],x.get('active_rtf',x.get('steady_rtf')),x.get('action_success'),x.get('internal_arm_age_sim_ms',{}).get('max')) for x in result])
