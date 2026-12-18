#!/usr/bin/env python3
"""Bounded ONE-server continuous experiment and read-only live recording."""
import argparse,errno,json,os,sys,time,subprocess,signal,re
import psutil
from pathlib import Path
def read_live_tail(path, offset):
 # DrvFS may briefly return ENODATA while another process appends or replaces a file.
 try:
  with path.open() as stream:
   stream.seek(offset)
   text = stream.read()
   return text, stream.tell()
 except OSError as error:
  if error.errno not in (errno.ENOENT, errno.ENODATA):
   raise
  return '', offset

# Detached campaign shells may inherit ignored SIGINT. Restore bounded cancellation.
signal.signal(signal.SIGINT, signal.default_int_handler)
R=Path(__file__).resolve().parents[2];p=argparse.ArgumentParser();p.add_argument('--preflight',action='store_true');p.add_argument('--no-record',action='store_true');p.add_argument('--output',type=Path,required=True);p.add_argument('--frozen',type=Path);p.add_argument('--case',type=Path);p.add_argument('--variant',default='development');p.add_argument('--return-navigation-probe',action='store_true');p.add_argument('--transport-probe',choices=['carry','turn','grasp_hold'],default='');p.add_argument('--layout',choices=['A','B'],default='A');p.add_argument('--probe',action='store_true');p.add_argument('--readiness-only',action='store_true');p.add_argument('--transit-probe',action='store_true');p.add_argument('--laser-probe',action='store_true');p.add_argument('--laser-loaded',action='store_true');p.add_argument('--gui',action='store_true');p.add_argument('--focused',action='store_true');p.add_argument('--single-target',choices=['salt_jar','mustard_bottle','tea_box'],default='');p.add_argument('--focus-target',choices=['salt_jar','mustard_bottle','tea_box'],default='salt_jar');p.add_argument('--items',type=int,choices=[1,2,3],default=3);p.add_argument('--seconds',type=int,default=1800);a=p.parse_args();subprocess.run([sys.executable,str(R/'tools/check_simulation_idle_v2.py')],check=True)
assert not a.return_navigation_probe or (a.focused and a.items==1 and not a.transport_probe),'Empty return probe is a focused one-item diagnostic only'
assert not a.transport_probe or (a.focused and a.items==1),'Transport probe is focused only'
assert not a.single_target or (a.items==1 and not a.probe and not a.focused),'Explicit single-target mode is development only'
out=a.output.resolve();assert out.is_relative_to(R/'log') and not out.exists();out.mkdir(parents=True);scene=out/'scene';subprocess.run([sys.executable,str(R/'tools/continuous/prepare_scene.py'),'--output',str(scene),'--layout',a.layout],check=True)
case = json.loads(a.case.read_text()) if a.case else None
if case:
 assert not (a.laser_probe or a.return_navigation_probe or (a.focused and a.frozen)), 'Frozen or special probes cannot use a focused case override'
 from scenario import apply
 if a.focused:
  case=dict(case,robot_start_map=[2.5,2.5,0.],amcl_prior_map=[2.5,2.5,0.])
 apply(scene,case,formal=bool(a.frozen))
if a.focused:
 assert not a.probe and a.items==1,'Focused pickup/delivery test is one item only, never a full continuous run'
 import yaml,math
 mf=json.loads((scene/'manifest.json').read_text());mf.update(robot_spawn=([2.5,2.5,.15,0.,0.,0.] if (a.transport_probe or os.environ.get('CONTINUOUS_LAUNCH_FILE')=='continuous_demo_final.launch.py') else [4.5,2.5,.15,0.,0.,math.pi/2]),focused_test=True,focused_target_class=a.focus_target,formal_acceptance_eligible=False,mode='focused_pickup_counter_delivery');(scene/'manifest.json').write_text(json.dumps(mf,indent=2));nav=yaml.safe_load((scene/'nav2_params.yaml').read_text());nav['global_costmap']['global_costmap']['ros__parameters']['always_send_full_costmap']=True;nav['amcl']['ros__parameters']['initial_pose'].update(x=mf['robot_spawn'][0],y=mf['robot_spawn'][1],yaw=mf['robot_spawn'][5]);(scene/'nav2_params.yaml').write_text(yaml.safe_dump(nav,sort_keys=False))
if a.return_navigation_probe:
 import yaml
 mf=json.loads((scene/'manifest.json').read_text());mf.update(robot_spawn=[6.39,2.30,.15,0.,0.,0.],mode='focused_empty_return_navigation',focused_test=True,formal_acceptance_eligible=False);(scene/'manifest.json').write_text(json.dumps(mf,indent=2));nav=yaml.safe_load((scene/'nav2_params.yaml').read_text());nav['amcl']['ros__parameters']['initial_pose'].update(x=6.39,y=2.30,yaw=0.);(scene/'nav2_params.yaml').write_text(yaml.safe_dump(nav,sort_keys=False))
if a.laser_probe:
 assert a.probe,'Laser fixture is a clearly labeled no-mission startup probe only'
 import yaml,math
 mf=json.loads((scene/'manifest.json').read_text());mf.update(robot_spawn=[6.72,2.1,.15,0.,0.,math.pi/2],formal_acceptance_eligible=False,mode='focused_stationary_laser_probe');(scene/'manifest.json').write_text(json.dumps(mf,indent=2));nav=yaml.safe_load((scene/'nav2_params.yaml').read_text());nav['amcl']['ros__parameters']['initial_pose'].update(x=6.72,y=2.1,yaw=math.pi/2);(scene/'nav2_params.yaml').write_text(yaml.safe_dump(nav,sort_keys=False))
if a.laser_loaded:
 assert a.laser_probe and a.probe
 import xml.etree.ElementTree as ET
 robot=ET.parse(scene/'robot.urdf');mf=json.loads((scene/'manifest.json').read_text());names=['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];values=dict(zip(names,mf['loaded_transport_joints']))
 for joint in robot.findall('ros2_control/joint'):
  if joint.get('name') not in values:continue
  for interface in joint.findall('command_interface')+joint.findall('state_interface'):
   if interface.get('name')!='position':continue
   val=interface.find("param[@name='initial_value']")
   if val is None:val=ET.SubElement(interface,'param',name='initial_value')
   val.text=str(values[joint.get('name')])
 robot.write(scene/'robot.urdf',encoding='unicode',xml_declaration=True);mf['initial_arm']=values;mf['probe_note']='empty gripper, carrying arm configuration for laser self-occlusion diagnosis; no mission';(scene/'manifest.json').write_text(json.dumps(mf,indent=2))
import hashlib
from ament_index_python.packages import get_package_prefix
prefixes={name:get_package_prefix(name) for name in ['perception_stage2','pick_place_orchestrator','base_placement_optimizer','mobile_manipulator_gazebo','mobile_manipulator_moveit_config','mobile_manipulator_nav','mobile_manipulator_description','mir_description','ur_description']}
assert Path(prefixes['perception_stage2'])==R/os.environ.get('CONTINUOUS_PERCEPTION_PREFIX',os.environ.get('CONTINUOUS_INSTALL_PREFIX','install/continuous_stove'))/'perception_stage2','Source the intended perception overlay last'
assert Path(prefixes['pick_place_orchestrator'])==R/os.environ.get('CONTINUOUS_ORCHESTRATOR_PREFIX',os.environ.get('CONTINUOUS_INSTALL_PREFIX','install/continuous_stove'))/'pick_place_orchestrator' and Path(prefixes['base_placement_optimizer'])==R/os.environ.get('CONTINUOUS_INSTALL_PREFIX','install/continuous_stove')/'base_placement_optimizer','Unexpected C++ artifact prefixes'
files=[p for prefix in prefixes.values() for p in Path(prefix).rglob('*') if p.is_file() and (p.suffix in ['.so','.py','.xml','.yaml','.json'] or p.name in ('orchestrator_node','optimizer_node_exe','perception_node','snapshot_grasp_probe'))]
mf=json.loads((scene/'manifest.json').read_text());weights=Path(os.environ.get('MIE1075_SEGMENTATION_MODEL') or mf['weights'])
learned_env={key:os.environ[key] for key in ('MIE1075_SEGMENTATION_MODEL','MIE1075_SEGMENTATION_DEVICE','MIE1075_LOCALIZATION_MODE','MIE1075_LOCALIZATION_MODEL','MIE1075_GRASP_RANKER','MIE1075_R5_TASK_RANKER','MIE1075_R7_LIFT_FAMILY_RANKER','MIE1075_BASE_SELECTION','MIE1075_BASE_RANKER','MIE1075_CHECKPOINT_CONFIRMATION','MIE1075_R2_PICKUP_ODOM_SEED','MIE1075_R2_LABEL_ALL','MIE1075_R2_EXPLORE','MIE1075_R2_EXPLORE_GRASP_ONLY','MIE1075_R2_REFERENCE_GEOMETRY','MIE1075_R2_VIRTUAL_LIFT_IK','MIE1075_R2_TEA_NARROW_FACE','MIE1075_R2_TEA_LIFT_125','MIE1075_R3_CLOCK_MODE','MIE1075_R3_RECOVERY_VIEW','MIE1075_R4_SUBDIVIDE_IK','MIE1075_R4_TEA_OPENING','MIE1075_R4_TWO_STAGE_LIFT','MIE1075_R4_BOUNDED_EVIDENCE','MIE1075_R4_BASE_LOOKAHEAD','MIE1075_R4_PLACE_LOOKAHEAD','MIE1075_R4_CLOSE_FRESH_REOBSERVE','MIE1075_R5_SALT_RETREAT','MIE1075_R5_DIVERSE_BASE','MIE1075_R5_BOUNDED_GRIPPER','MIE1075_R5_FRESH_OBSERVATION','MIE1075_R5_LOCALIZATION_AUDIT','MIE1075_R5_SALT_PLACE_SYMMETRY','MIE1075_R5_SALT_SCENE_REPLAN','MIE1075_R5_PREVIEW_LATERAL_FIRST','MIE1075_R2_MUSTARD_LIFT_PROBE','MIE1075_R5_LASER_NEAR_RANGE','MIE1075_R5_BOUNDED_ARM','MIE1075_R5_ISOLATED_OPTIMIZER','MIE1075_R5_INIT_ODOM_CHECKPOINT','MIE1075_R5_OPTIMIZER_RECEIPT','MIE1075_R5_OPTIMIZER_LOCAL_RECEIPT','MIE1075_R5_REDOCK_LATERAL_GUIDANCE','MIE1075_R5_DOCK_PARAM_ISOLATION','MIE1075_R5_SEEDED_TEA_RETREAT','MIE1075_R5_ISOLATED_PICKUP_PLAN','MIE1075_R5_CONTACT_SOURCE_WINDOW','MIE1075_R5_EXPERIMENT_TEA_NARROW_PRELOAD','MIE1075_R5_ISOLATED_GRIPPER','MIE1075_R5_SALT_STOW_RETRY','MIE1075_R5_OWNED_TEA_REDOCK_STOW','MIE1075_R5_OWNED_TEA_REDOCK_STOW_PLAN','MIE1075_R6_RECLAIM_BT','MIE1075_R7_ROUTE_CHECKPOINT_ANCHOR','MIE1075_R8_NATIVE_PAYLOAD_CONTACT','MIE1075_R8_TEA_WEST_PREVIEW') if os.environ.get(key)}
provenance={'source_head':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'branch':subprocess.check_output(['git','branch','--show-current'],text=True).strip(),'source_diff_sha256':hashlib.sha256(subprocess.check_output(['git','diff','HEAD','--','src','tools','config'])).hexdigest(),'package_prefixes':prefixes,'runtime_sha256':{str(f.relative_to(R)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},'weights':str(weights),'weights_sha256':hashlib.sha256(weights.read_bytes()).hexdigest(),'scene_sha256':{f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in scene.iterdir() if f.is_file()}}

from importlib.util import find_spec
provenance['resolved_python_modules'] = {
 name: find_spec(name).origin for name in (
  'perception_stage2.docking','perception_stage2.node','perception_stage2.continuous'
 )
}
provenance['variant']=a.variant
provenance['learned_environment']=learned_env
if case:
 provenance['case_sha256']=hashlib.sha256(a.case.read_bytes()).hexdigest()
 provenance['scenario_id']=case['scenario_id']
if a.frozen:
 frozen=json.loads(a.frozen.read_text());assert provenance['package_prefixes']==frozen['package_prefixes'],'Frozen package resolution changed';assert a.items==3 and not a.probe and not a.readiness_only and not a.transit_probe and not a.focused and not a.single_target,'Frozen cohort requires a complete initial-point3 sequence'
 if frozen.get('protocol_version') == 2:
  assert a.case and provenance['case_sha256'] in frozen['case_hashes'], 'Case absent from frozen manifest'
  assert a.seconds == frozen['seconds'] and a.no_record == frozen['no_record'], 'Frozen timing or recording changed'
  assert a.variant == frozen['variant'] and learned_env == frozen['learned_environment'], 'Frozen model configuration changed'
  assert provenance['source_diff_sha256'] == frozen['source_diff_sha256'], 'Runtime source patch changed'
 if provenance['source_head']!=frozen['control_source']:
  subprocess.run(['git','merge-base','--is-ancestor',frozen['control_source'],'HEAD'],check=True)
  changes=subprocess.check_output(['git','diff','--name-only',frozen['control_source'],'HEAD','--','src','tools','config'],text=True).splitlines();assert all(Path(f).suffix=='.md' for f in changes),'Runtime source changed since frozen control commit'
 for relative,wanted in frozen['artifact_sha256'].items():
  file=R/relative;assert file.is_file() and hashlib.sha256(file.read_bytes()).hexdigest()==wanted,'Frozen artifact changed: '+relative
 assert provenance['scene_sha256']['continuous_delivery_targets.yaml']==frozen['targets_sha256'],'Fixed targets changed'
 provenance['frozen_candidate_manifest']=str(a.frozen.resolve());provenance['frozen_candidate_sha256']=hashlib.sha256(a.frozen.read_bytes()).hexdigest()

(out/'runtime_manifest.json').write_text(json.dumps(provenance,indent=2))
if a.preflight:
 sys.exit(0)
ranked_base=os.environ.get('MIE1075_BASE_SELECTION') == '1'
if a.transport_probe == 'grasp_hold':
 tree='continuous_ranked_grasp_hold.xml' if ranked_base else 'continuous_grasp_hold.xml'
elif a.transport_probe:
 tree='continuous_probe_'+a.transport_probe+'.xml'
else:
 tree='continuous_stove_ranked_base.xml' if ranked_base else 'continuous_stove_full.xml'
env=os.environ.copy();env.update(MIE1075_RUN_ID=out.name,MIE1075_ATTEMPT_ID=out.name,MIE1075_SCENARIO_ID=case['scenario_id'] if case else 'reference',MIE1075_TRIAL_SEED=str(case['trial_seed']) if case else '',CONTINUOUS_RECORD='0' if a.no_record else '1',CONTINUOUS_SINGLE_TARGET=a.single_target,CONTINUOUS_CAPTURE_METADATA=str(out/'video_metadata.json'),GRASP_ADAPTER='NVIDIA',GRASP_SCENE=str(scene),GRASP_SECONDS=str(150 if a.probe else a.seconds),GRASP_RECORD_LAUNCH=os.environ.get('CONTINUOUS_LAUNCH_FILE','continuous_delivery.launch.py'),CONTINUOUS_READINESS_ONLY='1' if a.readiness_only else '0',CONTINUOUS_TRANSIT_PROBE='1' if a.transit_probe else '0',GRASP_OBSERVER='tools/continuous/observe.py',GRASP_SESSION_POINTER=str(out/'session.json'),GRASP_CAMPAIGN=os.environ.get('CONTINUOUS_CAMPAIGN','log/grasp_stage3/continuous_20261029'),CONTINUOUS_RETURN_NAVIGATION_PROBE='1' if a.return_navigation_probe else '0',CONTINUOUS_TRANSPORT_PROBE=a.transport_probe,GRASP_TREE=tree,GRASP_INTEGRATED='1',GRASP_GUI='1' if a.gui else '0',CONTINUOUS_PROBE='1' if a.probe else '0',CONTINUOUS_ITEMS=str(a.items));driver=subprocess.Popen([sys.executable,str(R/'tools/continuous/run_session.py'),'--allow-runtime-log-exceptions'],env=env,stdout=(out/'driver.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True);rec=None;raw=None;stop=out/'capture.stop';meta=out/'video_metadata.json';start=time.monotonic();finished=False;stop_sent=False;phase_seen=None;event_offset=0;log_offset=0;event_pending=""
(out/'runner_owner.json').write_text(json.dumps({'pid':os.getpid(),'create_time':psutil.Process().create_time(),'output':str(out),'driver_pid':driver.pid}))
try:
 while driver.poll() is None:
  pointer=out/'session.json'
  if pointer.exists():raw=Path(json.loads(pointer.read_text())['session'])
  if raw and (out/'stop.request').exists() and not stop_sent and (raw/'environment.json').exists():
   stop_sent=True;ee=env.copy();ee.update(json.loads((raw/'environment.json').read_text()));q=subprocess.run(['ros2','service','call','/continuous/stop','std_srvs/srv/Trigger','{}'],env=ee,capture_output=True,text=True,timeout=12);(out/'safe_stop_reply.json').write_text(json.dumps({'returncode':q.returncode,'stdout':q.stdout,'stderr':q.stderr,'wall_unix':time.time()}))
  if raw and (raw/'continuous_events.jsonl').exists():
   chunk,event_offset=read_live_tail(raw/'continuous_events.jsonl',event_offset)
   event_pending += chunk
   parts = event_pending.split('\n')
   event_pending = parts.pop()
   event = {}
   for line in reversed(parts):
    try:
     message = json.loads(line)
    except json.JSONDecodeError:
     # The live view is advisory. The verifier reads the original, closed journal.
     continue
    if isinstance(message, dict):
     event = message
     break
   phase=(event.get('active_class'),event.get('event'),event.get('step'))
   if event and phase!=phase_seen:
    phase_seen=phase;status={'wall_unix':time.time(),'event':event,'output':str(out),'raw_session':str(raw)};(out/'live_status.json').write_text(json.dumps(status));print('DEMO',phase,flush=True)
  # Driver budget is committed before its intentional node shutdown. The
  # driver owns cleanup once that receipt exists, even if the observer stopped.
  if raw and not (raw/'continuous_observer_result.json').exists() and not (raw/'driver_budget.json').exists():
   logfile=raw/'ros/latest/launch.log'
   if logfile.exists():
    chunk,log_offset=read_live_tail(logfile,log_offset)
    fatal=re.search(r'\[(orchestrator_node|continuous_mission|move_group|gazebo|parameter_bridge|perception_node)-\d+\].*process has died.*',chunk)
    if not fatal:
     fatal=re.search(r'\[python-\d+\].*process has died.*perception_stage2/lib/perception_stage2/perception_node',chunk)
    if fatal:
     (out/'infrastructure_failure.json').write_text(json.dumps({'reason':'critical active/startup node exited','line':fatal.group(0),'wall_unix':time.time(),'not_shutdown_only':True},indent=2));raise RuntimeError('Critical node failure; preserve evidence and stop owned processes: '+fatal.group(0))
  if not a.no_record and raw and (raw/'environment.json').exists() and rec is None:
   ee=env.copy();ee.update(json.loads((raw/'environment.json').read_text()));rec=subprocess.Popen([sys.executable,str(R/'tools/recording/live_gz_video.py'),'--output',str(out/'continuous_raw.mp4'),'--metadata',str(meta),'--stop-file',str(stop),'--seconds',str(a.seconds+120)],env=ee,stdout=(out/'encoder.log').open('w'),stderr=subprocess.STDOUT)
  if raw and (raw/'continuous_observer_result.json').exists() and rec and not finished:
   stop.write_text(str(time.monotonic()));rec.wait(timeout=30);finished=True
  if rec and rec.poll() is not None and not finished:raise RuntimeError('recorder exited before finalization')
  if time.monotonic()-start>(220 if a.probe else a.seconds+120):raise TimeoutError('parent deadline')
  time.sleep(.2)
finally:
 if rec and rec.poll() is None:stop.write_text(str(time.monotonic()));rec.wait(timeout=30)
 if driver.poll() is None:
  driver.send_signal(signal.SIGTERM)
  try:driver.wait(timeout=90)
  except subprocess.TimeoutExpired:driver.kill();driver.wait()
 summary={'output':str(out),'raw_session':str(raw),'driver_returncode':driver.returncode,'recording_finalized':meta.exists() and json.loads(meta.read_text()).get('finalized',False),'recording_enabled':not a.no_record,'safe_stop_requested':stop_sent,'probe':a.probe,'mission_items':a.items,'wall_seconds':time.monotonic()-start};(out/'run.json').write_text(json.dumps(summary,indent=2))
 if a.frozen:
  after=json.loads(a.frozen.read_text());bad=[relative for relative,wanted in after['artifact_sha256'].items() if not (R/relative).is_file() or hashlib.sha256((R/relative).read_bytes()).hexdigest()!=wanted];integrity={'passed':not bad and hashlib.sha256(a.frozen.read_bytes()).hexdigest()==provenance['frozen_candidate_sha256'],'changed_artifacts':bad,'candidate_manifest_sha256':hashlib.sha256(a.frozen.read_bytes()).hexdigest(),'scope':'same artifact hashes before startup and after owned shutdown; no runtime source/model/config substitution'};(out/'runtime_integrity_after.json').write_text(json.dumps(integrity,indent=2))
 print(json.dumps(summary))
