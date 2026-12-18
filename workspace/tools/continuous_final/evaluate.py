#!/usr/bin/env python3
"""Post-run independent physical verification. Never sends robot commands.
Acceptance is fixed before the final cohort; unknown evidence fails closed.
"""
import argparse,json,math,hashlib,re,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/perception_stage2'))
from perception_stage2.readiness_evidence import validate_readiness
from perception_stage2.joint_state_window import fixture_spec
from ament_index_python.packages import get_package_share_directory as share
from transport_geometry import measure as measure_transport
from recording_evidence import check_recording
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'final_edition'))
from settled_fixture import evaluate_initial
R=Path(__file__).resolve().parents[2];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--report',default='physical_acceptance_final_v1.json');a=p.parse_args();out=a.output;assert not (out/a.report).exists(),'Preserve prior derived reports';raw=Path(json.loads((out/'session.json').read_text())['session']);config_path=out/'scene/continuous_delivery_targets.yaml';config_path=config_path if config_path.exists() else R/'config/continuous_delivery_targets.yaml';config=yaml.safe_load(config_path.read_text());registry=json.loads((R/'src/perception_stage2/perception_stage2/kitchen_objects.json').read_text())['objects']
evidence_errors=[]
def rows(file):
 if not file.exists():return []
 result=[]
 for l in file.open():
  try:result.append(json.loads(l))
  except json.JSONDecodeError as error:evidence_errors.append({'file':str(file),'error':str(error)})
 return result
N=rows(raw/'navigation_events.jsonl');E=rows(raw/'continuous_events.jsonl');P=rows(raw/'continuous_journal/poses.jsonl');C=rows(raw/'continuous_journal/contacts.jsonl');J=rows(raw/'continuous_journal/joints.jsonl');checks={};results={};end=max((x['sim'] for x in P),default=0);targets={v['object_class']:v for v in config['targets'].values()};classes=[x['active_class'] for x in E if x['event']=='subtask_start'];missionids={x['mission_id'] for x in E};initial=next((x for x in E if x['event']=='initial_state'),None)
scenario=json.loads((out/'scene/manifest.json').read_text());audits=scenario.get('evaluation_only_contact_sensors',[]);world=ET.parse(out/'scene/world.sdf').find('world');expected_audits={(m.get('name'),link.get('name'),co.get('name')) for m in world.findall('model') if m.findtext('static') in ['true','1'] and m.get('name')!='ground_plane' for link in m.findall('link') for co in link.findall('collision')};actual_audits={(x['model'],x.get('link','link'),x['collision']) for x in audits};checks['all_modeled_static_collision_obstacles_audited']=expected_audits==actual_audits
environment=rows(raw/'continuous_journal/environment_contacts.jsonl');checks['no_independent_safety_abort']=not (raw/'evaluation_abort.json').exists();publisher_file=raw/'contact_publishers.json';publishers=json.loads(publisher_file.read_text()).get('sensors',[]) if publisher_file.exists() else [];checks['passive_environment_publishers_verified']=len(publishers)==len(expected_audits) and {x['topic'] for x in publishers}=={x['topic'] for x in audits} and all(x['publishers']>0 for x in publishers);checks['passive_environment_contact_events_received']=any('pick_table' in x['topic'] for x in environment) and any('counter' in x['topic'] for x in environment);checks['no_forbidden_environment_contacts']=not any('mobile_manipulator::' in c.get(n,{}).get('name','') for x in environment for c in x['msg'].get('contact',[]) for n in ['collision1','collision2']);checks['stable_physical_instance_ids']=bool(P) and all(len({o.get('id') for row in P for o in row['poses'] if o['name']==c})==1 for c in ['salt_jar','mustard_bottle','tea_box']);checks['all_three_initially_present']=bool(P) and all(any(o['name']==c for o in P[0]['poses']) for c in ['salt_jar','mustard_bottle','tea_box'])
case_path=out/'scene/initial_condition_case.json'
case=json.loads(case_path.read_text()) if case_path.exists() else None
declared_base=case['amcl_prior_map'] if case else [-4.,0.,0.]
if initial and P:
 reference=min(P,key=lambda r:abs(r['sim']-initial['sim']));robot=next((o for o in reference['poses'] if o['name']=='mobile_manipulator'),None);checks['independent_initial_base_pose']=robot is not None and math.hypot(robot.get('position',{}).get('x',0)+4,robot.get('position',{}).get('y',0))<.05
 readiness=validate_readiness(raw,initial,fixture_spec(Path(share('mobile_manipulator_gazebo'))/'config/gazebo_controllers.yaml',Path(share('mobile_manipulator_moveit_config'))/'config/mobile_manipulator.srdf'),initial['mission_id']);checks['prospective_initial_readiness_and_raw_input_replay']=readiness['passed'];checks['initial_measured_stowed_arm']=readiness['passed'];checks['initial_gripper_matches_documented_empty_fixture']=readiness['passed']
 initial_supported=[]
 for cls in ['salt_jar','mustard_bottle','tea_box']:
  o=next((o for o in reference['poses'] if o['name']==cls),None)
  initial_supported.append(o is not None and abs(o.get('position',{}).get('z',0)-registry[cls]['height']/2-.6)<.005 and 4.0<o.get('position',{}).get('x',0)<5.0 and 3.8<o.get('position',{}).get('y',0)<4.4)
 checks['initial_all_objects_on_pickup_support']=all(initial_supported)
 if case:
  try:
   settled=evaluate_initial(case,initial['sim'],P)
  except (KeyError,ValueError,TypeError) as error:
   settled={'passed':False,'error':str(error)}
  (out/'settled_initial_conditions.json').write_text(json.dumps(settled,indent=2)+'\n')
  checks['independent_initial_base_pose']=settled.get('checks',{}).get('robot_settled_xy',False) and settled.get('checks',{}).get('robot_settled_heading',False)
  checks['case_initial_conditions_match']=settled['passed']
else:
 for k in ['independent_initial_base_pose','initial_measured_stowed_arm','initial_gripper_matches_documented_empty_fixture','initial_all_objects_on_pickup_support']:checks[k]=False
checks['all_three_simultaneously_present_at_end']=bool(P) and all(any(o['name']==c for o in P[-1]['poses']) for c in ['salt_jar','mustard_bottle','tea_box'])
accepted={e['active_class']:e['goal_id'] for e in E if e['event']=='action_accepted'};feedback=[e for e in E if e['event']=='bt_feedback'];checks['feedback_correlated_to_actual_goal_UUID']=bool(feedback) and all(e.get('goal_id')==accepted.get(e.get('active_class')) for e in feedback)
consumers=[e for e in E if e['event']=='return_consumers_synchronized'];checks['both_return_TF_and_scenes_synchronized']=len(consumers)==2 and all(set(e['static_counter_alignment'])=={'central','optimizer'} and all('attached_ids' in v and not v['attached_ids'] and v['error_m']<.025 and all(x is not None and x<.025 for x in v['placed_object_errors_m'].values()) for v in e['static_counter_alignment'].values()) for e in consumers)
launchlog=raw/'ros/latest/launch.log';checks['one_Gazebo_server_start_in_run']=launchlog.exists() and len(re.findall(r'\[gazebo-\d+\]: process started',launchlog.read_text()))==1
checks['no_intermediate_HOME_goal']=not any(e['event']=='goal_sent' and math.hypot(e.get('position',[99,99])[0]+4,e.get('position',[99,99])[1])<.05 for e in N)
checks['one_mission_id']=len(missionids)==1;checks['initial_pose_recorded']=initial is not None and np.linalg.norm(np.array(initial['base_pose'][:2])-declared_base[:2])<.25 and (not case or abs(math.remainder(initial['base_pose'][2]-declared_base[2],math.tau))<.15);checks['monotonic_sim']=all(y['sim']>=x['sim']-.002 for x,y in zip(P,P[1:]));checks['sequence_runtime_complete']=any(x['event']=='sequence_complete' for x in E);checks['three_subtasks']=classes==['salt_jar','mustard_bottle','tea_box'];checks['no_intermediate_initial_route']=sum(x['event']=='initial_route_complete' for x in E)==1
base=[]
for row in P:
 for v in row['poses']:
  if v['name']=='mobile_manipulator':base.append((row['sim'],np.array([v.get('position',{}).get(k,0) for k in 'xyz'])))
checks['one_external_request']=sum(x['event']=='external_request' for x in E)==1
checks['source_sim_clock_monotonic']=all(y.get('source_sim',y['sim'])>=x.get('source_sim',x['sim']) for x,y in zip(P,P[1:]))
checks['no_large_base_pose_jump']=bool(base) and max((np.linalg.norm(y[1][:2]-x[1][:2]) for x,y in zip(base,base[1:])),default=99)<.20
checks['meaningful_initial_navigation']=bool(base) and max((np.linalg.norm(v[1][:2]-base[0][1][:2]) for v in base),default=0)>8
path=sum(np.linalg.norm(y[1][:2]-x[1][:2]) for x,y in zip(base,base[1:]))
for cls in classes:
 t=targets[cls];spec=registry[cls];ev=[x for x in E if x.get('active_class')==cls];done=next((x for x in ev if x['event']=='action_result' and x.get('success')),None);start=next(x for x in ev if x['event']=='subtask_start');samples=[];allposes=[]
 for row in P:
  obj=next((o for o in row['poses'] if o['name']==cls),None)
  if not obj:continue
  pos=np.array([obj.get('position',{}).get(k,0) for k in 'xyz']);q=[obj.get('orientation',{}).get(k,0) for k in ['x','y','z','w']];rot=Rotation.from_quat(q);bottom=pos+rot.apply([0,0,-spec['height']/2]);tilt=math.degrees(math.acos(np.clip(rot.as_matrix()[2,2],-1,1)));sample={'sim':row['sim'],'position':pos.tolist(),'bottom':bottom.tolist(),'tilt_deg':tilt,'rotation':rot};allposes.append(sample)
  if done and row['sim']>=done['sim']:samples.append(sample)
 accepted=bool(samples);forbidden=[];finger={'left':False,'right':False};pairs={}
 for row in C:
  if row['class']!=cls:continue
  for contact in row['msg'].get('contact',[]):
   names=[contact.get('collision1',{}).get('name',''),contact.get('collision2',{}).get('name','')];other=next((v for v in names if not v.startswith(cls+'::')),'');pairs[other]=pairs.get(other,0)+1
   if 'finger_left' in other or 'finger_right' in other:
    if start['sim']-.1<=row['sim']<=(done['sim']+.2 if done else end):finger['left' if 'finger_left' in other else 'right']=True;continue
    forbidden.append({'sim':row['sim'],'other':other,'reason':'unrequested/previously delivered object touched outside its own active subtask'});continue
   if other.startswith('pick_table::'):continue
   if cls=='tea_box' and other.startswith('place_table::') and ('base_col' in other or other.endswith('::base')):continue
   if cls!='tea_box' and other.startswith('kitchen_east_counter::') and ('top' in other):continue
   forbidden.append({'sim':row['sim'],'other':other,'maximum_depth':max(contact.get('depth',[0]),default=0)})
 if samples:
  target=np.array(t['bottom_center_m']);xy=max(np.linalg.norm(np.array(s['bottom'][:2])-target[:2]) for s in samples);zerr=max(abs(s['bottom'][2]-target[2]) for s in samples);tilt=max(s['tilt_deg'] for s in samples);drift=max(np.linalg.norm(np.array(s['position'])-samples[0]['position']) for s in samples);duration=samples[-1]['sim']-samples[0]['sim'];supported=True
  for sample in samples:
   if spec.get('shape')=='box':
    corners=np.array([[sx*spec['width']/2,sy*spec['depth']/2,-spec['height']/2] for sx in [-1,1] for sy in [-1,1]]);corners=sample['rotation'].apply(corners)+sample['position'];minxy=corners[:,:2].min(axis=0);maxxy=corners[:,:2].max(axis=0)
   else:minxy=np.array(sample['bottom'][:2])-spec['radius'];maxxy=np.array(sample['bottom'][:2])+spec['radius']
   bounds=([4.22,-4.23],[4.78,-3.77]) if cls=='tea_box' else ([7.15,-1.8],[7.9,4.5]);supported &=bool(np.all(minxy>=bounds[0]) and np.all(maxxy<=bounds[1]))
  lift=max((s['bottom'][2] for s in allposes if s['sim']>=start['sim']),default=.6)-.6
  gates={'action_success':bool(done),'finger_contacts_both':all(finger.values()),'physical_lift_ge100mm':lift>=.1,'xy_error_le20mm':xy<=.020,'support_height_error_le5mm':zerr<=.005,'upright_le5deg':tilt<=5,'drift_le5mm':drift<=.005,'whole_footprint_supported':supported,'post_retreat_ge10sim':duration>=10,'fresh_final_simultaneous_pose':end-samples[-1]['sim']<=.1,'no_forbidden_contacts':not forbidden}
  final={'xy_error_m':xy,'bottom_height_error_m':zerr,'max_tilt_deg':tilt,'drift_m':drift,'stability_sim_s':duration,'max_vertical_excursion_m':lift,'final_bottom':samples[-1]['bottom']}
 else:gates={'action_success':bool(done),'post_retreat_evidence_present':False};final={}
 # Measured opening onset and pre-opening support gap. 10Hz joint
 # sampling makes this an interval estimate, not a contact sensor claim.
 place_events=[x for x in ev if x['event']=='bt_feedback' and x.get('step')=='EXECUTE_PLACE'];detach_events=[x for x in ev if x['event']=='bt_feedback' and x.get('step') in ['DETACH_PAYLOAD','CLEAR_RELEASE']];opening=None
 if place_events and detach_events:
  lo=place_events[0]['sim'];hi=detach_events[0]['sim'];finger_rows=[]
  for row in J:
   msg=row['msg'];st=msg['header']['stamp']['sec']+msg['header']['stamp']['nanosec']*1e-9;vals=dict(zip(msg['name'],msg['position']))
   if lo-.5<=st<=hi+.2 and 'finger_left_joint' in vals and 'finger_right_joint' in vals:finger_rows.append((st,vals['finger_left_joint']+vals['finger_right_joint']))
  if finger_rows:
   baseline=min(v for st,v in finger_rows);opening=next((st for st,v in finger_rows if v>baseline+.004),None)
  if opening is not None:
   gates['measured_gripper_opening']=any(.01+v>spec.get('width',2*spec['radius'])+.015 for st,v in finger_rows if st>=opening)
   gap=[s['bottom'][2]-t['support_height_m'] for s in allposes if opening-.30<=s['sim']<=opening]
   final['opening_first_measured_sim']=opening;final['preopening_gap_interval_m']=[min(gap),max(gap)] if gap else None;final['release_semantics']='small-clearance settling, NOT verified contact-before-opening; opening timing sampled10Hz'
 gates.setdefault('measured_gripper_opening',False)
 if done:
  stow_checks=[]
  for row in J:
   msg=row['msg'];stamp=msg['header']['stamp']['sec']+msg['header']['stamp']['nanosec']*1e-9
   if not done['sim']-.15<=stamp<=done['sim']+.5:continue
   values=dict(zip(msg['name'],msg['position']));names=['ur5e_'+k+'_joint' for k in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
   if all(k in values for k in names):stow_checks.append(max(abs(values[k]-v) for k,v in zip(names,[0.,-1.5708,1.5708,0.,0.,0.])))
  final['measured_stow_max_joint_error_rad']=min(stow_checks) if stow_checks else None;gates['measured_safe_stow']=bool(stow_checks) and min(stow_checks)<.01
 else:gates['measured_safe_stow']=False
 # Initial lift is measured in the LIFT phase through first withdrawal, separately
 # from the later overhead wrist-family transfer.
 lift_events=[x for x in ev if x['event']=='bt_feedback' and x.get('step')=='LIFT']
 withdrawal=[x for x in ev if x['event']=='bt_feedback' and x.get('step') in ['RETREAT_PICK','RETREAT'] and lift_events and x['sim']>lift_events[0]['sim']]
 if lift_events:
  limit=withdrawal[0]['sim'] if withdrawal else lift_events[-1]['sim']
  initial_lift=max((s['bottom'][2] for s in allposes if lift_events[0]['sim']<=s['sim']<=limit),default=.6)-.6
  final['initial_lift_m']=initial_lift;gates['physical_lift_ge100mm']=initial_lift>=.1
 # Verify the map-anchored estimated geometry remained inside its declared
 # conservative occupancy allowance, using evaluation truth only AFTER run.
 anchor=next((x for x in ev if x['event']=='placed_model_anchored'),None);ack=next((x for x in ev if x['event']=='scene_persistence_readback'),None);gates['placed_scene_acknowledged']=anchor is not None and ack is not None and 'payload_'+cls in ack.get('placed_ids',[]) and not ack.get('attached_ids',[])
 if anchor and samples:
  predicted=np.array(anchor['map_pose']['position']);displacements=np.array([np.array(s['position'])-predicted for s in samples]);final['max_estimate_xy_discrepancy_m']=float(np.linalg.norm(displacements[:,:2],axis=1).max());final['max_estimate_z_discrepancy_m']=float(abs(displacements[:,2]).max());gates['estimated_placed_occupancy_bounds_hold']=final['max_estimate_xy_discrepancy_m']<=.05 and final['max_estimate_z_discrepancy_m']<=.02
  # Independently require actual pickup and loaded-delivery base travel,
 # not only Nav2/MoveIt result codes. No ground truth feeds runtime.
 pick_end=next((x['sim'] for x in ev if x['event']=='bt_feedback' and x.get('step')=='OPEN_OBSERVATION'),None)
 carry_start=next((x['sim'] for x in ev if x['event']=='bt_feedback' and x.get('step')=='NAVIGATE_TO_PLACE'),None)
 def path_between(lo,hi):
  segment=[v for st,v in base if lo<=st<=hi];return float(sum(np.linalg.norm(y[:2]-x[:2]) for x,y in zip(segment,segment[1:])))
 if pick_end is not None:
  final['pickup_base_path_m']=path_between(start['sim'],pick_end);gates['actual_pickup_navigation']=final['pickup_base_path_m']>=1.0
 else:gates['actual_pickup_navigation']=False
 if carry_start is not None and done:
  final['loaded_delivery_base_path_m']=path_between(carry_start,done['sim']);gates['actual_loaded_navigation']=final['loaded_delivery_base_path_m']>=1.0
 else:gates['actual_loaded_navigation']=False
 nav=[x for x in N if start['sim']<=x.get('clock_sim',-1)<=(done['sim'] if done else end)]
 final['nav2_success_results']=sum(x['event']=='result' and x.get('result_code')==4 for x in nav)
 gates['pickup_and_delivery_nav2_results']=final['nav2_success_results']>=2
 results[cls]={'passed':all(gates.values()),'gates':gates,'measurements':final,'contact_categories':pairs,'forbidden_contact_samples':forbidden[:100],'forbidden_contact_sample_count':len(forbidden),'post_retreat_sim_start':done['sim'] if done else None}
# Consecutive subtask starts must continue from the immediately preceding
# empty clearance result, with no initial route repeated. Compare measured TF.
starts=[e for e in E if e['event']=='subtask_start'];continuity=[]
for previous,current in zip(starts,starts[1:]):
 preceding=[e for e in E if previous['sim']<=e['sim']<=current['sim'] and e['event'] in ['empty_base_clearance_result','subtask_wait_complete']]
 last=preceding[-1] if preceding else None
 err=float(np.linalg.norm(np.array(current['base_pose'][:2])-np.array(last['base_pose'][:2]))) if last else None
 continuity.append({'from':previous['active_class'],'to':current['active_class'],'measured_base_discontinuity_m':err,'passed':err is not None and err<.05})
checks['subtasks_continue_from_actual_prior_state']=len(continuity)==2 and all(x['passed'] for x in continuity)
last_done=max((x['sim'] for x in E if x['event']=='action_result' and x.get('success')),default=end)
checks['all_final_stability_ge20sim']=end-last_done>=20
# New final-candidate transport criterion is fixed before its cohort. No
# manually repaired evidence, no posthoc nearest wheel-only message fallback.
readiness=locals().get('readiness',{'passed':False,'failures':['missing initial evidence']})
checks['prospective_initial_readiness_and_raw_input_replay']=readiness['passed']
readiness_events=[e for e in E if e['event']=='readiness_accepted'];checks['online_readiness_ack_precedes_initial_event']=initial is not None and len(readiness_events)==1 and readiness_events[0]['monotonic']<=initial['monotonic'] and readiness_events[0].get('snapshot_sha256')==initial.get('readiness_snapshot_sha256')
applied=[e for e in E if e['event']=='loaded_profile_applied'];restored=[e for e in E if e['event']=='loaded_profile_restored']
checks['mustard_only_loaded_profile_acknowledged_and_restored']=len(applied)==1 and len(restored)==1 and applied[0]['active_class']=='mustard_bottle' and restored[0]['active_class']=='mustard_bottle' and all(e.get('stationary_confirmed') for e in applied+restored)
transport=[];transport_missing=[];checks['loaded_model_snapshot_correlated_and_parameters_verified']=False;checks['runtime_positive_envelope_inside_navigation_footprint']=False;modelpath=raw/'mustard_loaded_navigation_model.json'
if modelpath.exists() and len(applied)==1:
 model=json.loads(modelpath.read_text());checks['runtime_positive_envelope_inside_navigation_footprint']=model.get('carried_footprint',{}).get('inside_existing_footprint') is True;profile=yaml.safe_load((R/'config/continuous_transport_profile.yaml').read_text());checks['loaded_model_snapshot_correlated_and_parameters_verified']=initial is not None and hashlib.sha256(modelpath.read_bytes()).hexdigest()==applied[0].get('model_snapshot_sha256') and model.get('mission_id')==initial['mission_id'] and model.get('class')=='mustard_bottle' and model['attached_object']['object']['id']=='payload_mustard_bottle' and model.get('profile')==profile and abs(model['sim']-applied[0]['sim'])<.1 and all(model['original_parameters'].get(node)==cfg['baseline'] and model['actual_parameters'].get(node)==cfg['loaded'] for node,cfg in profile['nodes'].items()) and len(restored)==1 and all(restored[0]['parameters'].get(node)==cfg['baseline'] for node,cfg in profile['nodes'].items());attachment=model['attached_object']['object'];feedback=[e for e in E if e.get('active_class')=='mustard_bottle' and e['event']=='bt_feedback'];nav=[e for e in feedback if e.get('step')=='NAVIGATE_TO_PLACE'];nav_end=next((e['sim'] for e in feedback if nav and e['sim']>nav[0]['sim'] and e.get('step') in ['PREPARE_PLACE','VALIDATE_HELD_MODEL']),None)
 if nav and nav_end:
  ts=[r['source_sim'] for r in P]
  for row in rows(raw/'continuous_journal/tf_snapshots.jsonl'):
   tf=row['transforms'].get('base_footprint<-ur5e_tool0')
   if tf is None:continue
   st=tf['header']['stamp'];t=st['sec']+st['nanosec']*1e-9
   if not applied[0]['sim']<=t<=nav_end:continue
   # Bracketed timestamp interpolation only; no closest-state substitution.
   import bisect
   index=bisect.bisect_left(ts,t);value=measure_transport(P[max(0,index-2):index+2],tf,attachment)
   if value:transport.append(value)
   else:transport_missing.append(t)
checks['transport_independent_measurements_complete']=len(transport)>=10 and not transport_missing
checks['transport_model_full_primitive_containment_ge0_5mm']=bool(transport) and min(v['analytic_containment_margin_m'] for v in transport)>=.0005
checks['transport_semantic_cap_axis_preserved']=bool(transport) and all(v['relative_axis_error_deg']<90 for v in transport)
checks['transport_payload_within_existing_navigation_footprint']=bool(transport) and all(all(v['base_bounds_min'][i]>=-extent and v['base_bounds_max'][i]<=extent for i,extent in enumerate([.505,.36])) for v in transport)
checks['online_transport_monitor_evidence']=bool(rows(raw/'continuous_journal/transport_monitor.jsonl'))
acks=[e for e in N if e['event']=='loaded_profile_ack'];loaded_goals=[e for e in N if e['event']=='goal_sent' and e.get('require_hold') and applied and applied[0]['sim']<=e['clock_sim']<=(restored[0]['sim'] if restored else end)]
checks['loaded_profile_precedes_Nav2_goal']=bool(acks) and all(e.get('success') for e in acks) and bool(loaded_goals) and applied[0]['sim']<=min(e['clock_sim'] for e in loaded_goals)
metadata=out/'video_metadata.json';video=json.loads(metadata.read_text()) if metadata.exists() else {};complete=next((e for e in E if e['event']=='sequence_complete'),None)
runinfo=json.loads((out/'run.json').read_text());recording_check=check_recording(video,initial,complete,rows(out/'video_metadata.frames.jsonl')) if runinfo.get('recording_enabled',True) else {'passed':True,'status':'explicitly disabled before launch; physical result only, no video claim','decode_required_separately':False};checks['requested_recording_finalized_and_covers_own_full_timeline']=recording_check['passed']
relative_motion={'axis_change_from_first_navigation_sample_deg':max((math.degrees(math.acos(float(np.clip(np.dot(v['relative_axis_tool'],transport[0]['relative_axis_tool']),-1,1)))) for v in transport),default=None),'center_change_from_first_navigation_sample_m':max((float(np.linalg.norm(np.array(v['relative_center_tool_m'])-np.array(transport[0]['relative_center_tool_m']))) for v in transport),default=None),'reference':'first timestamp-qualified loaded navigation sample, distinct from runtime model error'}
transport_summary={'actual_relative_motion':relative_motion,'samples':len(transport),'missing_timestamps':transport_missing,'minimum_containment_margin_m':min((v['analytic_containment_margin_m'] for v in transport),default=None),'maximum_world_tilt_deg':max((v['world_tilt_deg'] for v in transport),default=None),'maximum_relative_axis_error_deg':max((v['relative_axis_error_deg'] for v in transport),default=None),'maximum_relative_center_error_m':max((v['relative_center_error_m'] for v in transport),default=None),'criterion':'full matching cylinder primitive positive padded model20mmrad/10mmaxial, remaining>=0.5mm, no forbidden contacts, existingfootprint; not final upright threshold'}
(out/'transport_independent_samples.json').write_text(json.dumps(transport,indent=2))
runtime_manifest=json.loads((out/'runtime_manifest.json').read_text());integrity_path=out/'runtime_integrity_after.json';integrity=json.loads(integrity_path.read_text()) if integrity_path.exists() else {}
checks['same_frozen_candidate_artifacts_before_and_after']=integrity.get('passed') is True and bool(runtime_manifest.get('frozen_candidate_sha256')) and integrity.get('candidate_manifest_sha256')==runtime_manifest.get('frozen_candidate_sha256')
commands=rows(raw/'continuous_journal/execution_trajectories.jsonl');controller=rows(raw/'continuous_journal/controller_states.jsonl')
checks['actual_execution_PVA_fields']=bool(commands) and all(len(v['msg']['joint_trajectory']['points'])>1 and all(all(len(p.get(field,[]))==len(v['msg']['joint_trajectory']['joint_names']) and all(math.isfinite(x) for x in p[field]) for field in ['positions','velocities','accelerations']) for p in v['msg']['joint_trajectory']['points']) for v in commands)
checks['actual_controller_feedback_present']=bool(controller)
checks['journal_no_malformed_records']=not evidence_errors
checks['required_joint_trajectory_evidence_present']=bool(J)
checks['all_transfers_passed']=len(results)==3 and all(x['passed'] for x in results.values());physical=all(checks.values());summary={'schema':'continuous-physical-prospective-final-v1','readiness':{k:v for k,v in readiness.items() if k!='snapshot'},'recording_check':recording_check,'evidence_errors':evidence_errors,'mustard_transport':transport_summary,'verifier_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'registry_sha256':hashlib.sha256((R/'src/perception_stage2/perception_stage2/kitchen_objects.json').read_bytes()).hexdigest(),'full_continuous_strict_success':physical,'checks':checks,'per_object':results,'raw_session':str(raw),'mission_ids':sorted(missionids),'continuity':continuity,'static_contact_audit_coverage':{'expected_collisions':len(expected_audits),'configured_sensors':len(actual_audits),'missing':sorted(expected_audits-actual_audits)},'physical_base_path_m':float(path),'final_sim':end,'final_post_retreat_sim_s':end-last_done,'target_configuration_sha256':hashlib.sha256(config_path.read_bytes()).hexdigest(),'scope':'one world/server and one external request; focused subsets never count as full3 success','contact_sampling':'payload20Hz plus every observed pair transition; independent static contact sensors configured1000Hz (per-topic received counts retained), actual publishers must be discovered; contact-event streams have no empty heartbeat, not a formal proof against sub-callback contacts','truth_policy':'independent evaluation only, never runtime target or steering input'}
(out/a.report).write_text(json.dumps(summary,indent=2,default=lambda x:x.item() if hasattr(x,"item") else str(x)));print(json.dumps(summary,indent=2,default=lambda x:x.item() if hasattr(x,"item") else str(x)))
