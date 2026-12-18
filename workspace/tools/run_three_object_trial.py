#!/usr/bin/env python3
import os
"""One bounded task-owned trial; ledger, exact artifacts, no autonomous loop."""
import argparse,datetime,hashlib,json,os,signal,subprocess,sys,time,csv
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];D=Path(os.environ.get('THREE_OBJECT_EVIDENCE_ROOT',str(R/'docs/verification/three_object_completion_20261028'))).resolve();L=D/'trials.json'
p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--kind',choices=['baseline','observation','pick','transport','placement','local','navigation','mission'],required=True);p.add_argument('--fixture',type=Path,required=True);p.add_argument('--seconds',type=int,default=650);p.add_argument('--gui',action='store_true');p.add_argument('--attach-gui',action='store_true',help='GUI-only client after server ready; avoids combined-start handshake');p.add_argument('--repetition',type=int,default=0);a=p.parse_args();assert not(a.gui and a.attach_gui);assert 60<=a.seconds<=900
assert D.is_relative_to(R/'docs/verification');window=json.load(open(D/'SESSION.json'));assert window['status']=='active';assert time.time()<window['last_experiment_start_epoch'] and time.time()+a.seconds+90<window.get('trial_cleanup_deadline_epoch',window['deadline_epoch']);assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='teng/three-object-fetch-20261028';rows=json.load(open(L));assert not any(v['id']==a.id for v in rows);complete=a.kind in ['baseline','mission']
if complete:
 limit=1 if a.kind=='baseline' else window.get('full_mission_limit')
 if limit is not None:assert sum(v['kind']==a.kind for v in rows)<int(limit)
else:
 limit=window.get('focused_limit',20)
 if limit is not None:assert sum(v['kind'] not in ['baseline','mission'] for v in rows)<int(limit)
for proc in psutil.process_iter(['pid','name','status','cmdline']):
 if proc.info['status']=='zombie':continue
 command=' '.join(proc.info['cmdline'] or [])
 assert proc.info['name'] not in ['gz','move_group','orchestrator_node','parameter_bridge'] and not command.startswith('gz sim ') and not(proc.info['name']=='ruby' and '/gz sim' in command),f'Existing ROS/Gazebo PID {proc.pid}; no duplicate launch'
from ament_index_python.packages import get_package_prefix
prefix=get_package_prefix('pick_place_orchestrator');assert Path(prefix).resolve()==R/os.environ.get('THREE_OBJECT_INSTALL_BASE','install/three_object_completion')/'pick_place_orchestrator';import perception_stage2
assert Path(perception_stage2.__file__).resolve().is_relative_to(R/os.environ.get('THREE_OBJECT_INSTALL_BASE','install/three_object_completion'))
fixture=a.fixture.resolve();assert fixture.is_relative_to(R);mf=json.load(open(fixture/'manifest.json'));
if a.kind in ['pick','transport','local']:
 expected=dict(zip(['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']],[-2.331879,-2.865288,1.990366,-2.966671,.611082,1.570796]));assert mf.get('wrist1_turns_before_grasp',0) in [0,1];expected['ur5e_wrist_1_joint']+=float(mf.get('wrist1_turns_before_grasp',0))*6.283185307179586;assert all(abs(float(mf.get('initial_arm',{}).get(k,999))-v)<1e-5 for k,v in expected.items()),'Focused test requires explicit active-observation initial fixture'
if a.kind=='mission':assert mf.get('formal_acceptance_eligible') and mf['robot_spawn']==[-4.,0.,.15,0.,0.,0.] and len(mf['objects'])==3,'Full mission requires documented distant initial pose and all3objects'
if a.kind=='placement':assert mf.get('mode')=='focused_side_placement' and mf.get('grasp_style')=='side'
log_root=Path(os.environ.get('THREE_OBJECT_LOG_ROOT',str(R/'log/three_object_completion'))).resolve();assert log_root.is_relative_to(R/'log');log_root.mkdir(parents=True,exist_ok=True);folder=log_root/a.id;folder.mkdir(exist_ok=False);sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();tree={'baseline':'v2_checked_withdraw_full.xml','observation':'kitchen_objects_pick.xml','pick':mf.get('test_tree','kitchen_objects_pick.xml'),'transport':mf.get('test_tree','kitchen_objects_loaded_transport.xml'),'placement':'kitchen_objects_place_side.xml','local':'kitchen_objects_local.xml','navigation':'three_object_navigation_probe.xml','mission':mf.get('mission_tree','kitchen_objects_full.xml')}[a.kind]
tree_file=Path(prefix)/'share/pick_place_orchestrator/behavior_trees'/tree;assert tree_file.is_file(),'Missing installed tree';assert a.kind=='baseline' or repr(tree) in (Path(prefix)/'share/pick_place_orchestrator/launch/kitchen_objects_orchestrator.launch.py').read_text(),'Installed launch does not accept tree'
pyroot=Path(perception_stage2.__file__).resolve().parent;pyhashes={p.name:sha(p) for p in pyroot.glob('*.py')};assert all(sha(R/'src/perception_stage2/perception_stage2'/n)==h for n,h in pyhashes.items()),'Installed perception differs from source'
item={'id':a.id,'perception_module_sha256':pyhashes,'orchestrator_launch_sha256':sha(Path(prefix)/'share/pick_place_orchestrator/launch/kitchen_objects_orchestrator.launch.py'),'repetition':a.repetition,'cohort':os.environ.get('THREE_OBJECT_COHORT_ID','development'),'control_source_commit':os.environ.get('THREE_OBJECT_CONTROL_SOURCE',subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()),'physics_random_seed':None,'kind':a.kind,'scenario_seed':0,'planning_seed':1075,'seed_policy':'deterministic fixed scene; PlanPlace MT19937 seed1075','utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'control_src_dirty_files':subprocess.check_output(['git','diff','--name-only','--','src'],text=True).splitlines(),'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'fixture':str(fixture),'tree':tree,'folder':str(folder),'prefix':prefix,'binary_sha256':sha(Path(prefix)/'lib/pick_place_orchestrator/orchestrator_node'),'behavior_library_sha256':sha(Path(prefix)/'lib/libpick_place_orchestrator_lib.so'),'ld_library_path':os.environ.get('LD_LIBRARY_PATH',''),'gui_requested':a.gui or a.attach_gui,'tree_sha256':sha(Path(prefix)/'share/pick_place_orchestrator/behavior_trees'/tree),'fixture_sha256':{n:sha(fixture/n) for n in ['manifest.json','world.sdf','robot.urdf','nav2_params.yaml','bridge_config.yaml'] if (fixture/n).exists()},'status':'starting'};rows.append(item)
def save():
 tmp=L.with_suffix('.tmp');tmp.write_text(json.dumps(rows,indent=2)+'\n');tmp.replace(L);(folder/'trial.json').write_text(json.dumps(item,indent=2)+'\n')
 table=D/'trial_ledger.csv';fields=['id','kind','status','source_commit','wall_seconds','driver_exit','session']
 with table.with_suffix('.tmp').open('w') as f:
  writer=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');writer.writeheader();writer.writerows({k:r.get(k,'') for k in fields} for r in rows)
 table.with_suffix('.tmp').replace(table)
 if 'three_object_closeout' in str(D):
  livepath=D/'LIVE_STATUS.json';live=json.load(open(livepath)) if livepath.exists() else {};live.update(current_source=item['source_commit'],running_trial=item['id'] if item['status'] in ['starting','running'] else None,last_trial=item['id'],last_trial_status=item['status'],last_raw_session=item.get('session'),full_attempts_started=sum(v['kind']=='mission' for v in rows),focused_starts=sum(v['kind'] not in ['baseline','mission'] for v in rows),deadline_utc=window.get('deadline_utc'));tmp=livepath.with_suffix('.tmp');tmp.write_text(json.dumps(live,indent=2)+'\n');tmp.replace(livepath)
save();env=os.environ.copy();
if 'three_object_closeout' in str(D):env['GRASP_AUTH_SESSION']=str(D/'SESSION.json')
env['THREE_OBJECT_REQUEST_IDS']='1' if 'three_object_closeout' in str(D) else '0';env['THREE_OBJECT_COHORT']='1';env['THREE_OBJECT_INITIAL_REQUEST']='1' if a.kind in ['mission','navigation'] else '0';env['THREE_OBJECT_CHECKPOINT_ROUTE']='1' if a.kind in ['mission','navigation'] else '0';env.pop('KITCHEN_TARGET_CLASS',None);env.update(GRASP_ADAPTER='NVIDIA',GRASP_CAMPAIGN=os.environ.get('THREE_OBJECT_CAMPAIGN_LOG','log/grasp_stage3/three_object_completion_20261028'),GRASP_SCENE=str(fixture),GRASP_SECONDS=str(a.seconds),GRASP_RECORD_LAUNCH='stage4_fast_recorded.launch.py' if a.kind=='baseline' else 'kitchen_objects_recorded.launch.py',GRASP_OBSERVER='tools/observe_overnight.py',GRASP_TREE=tree,GRASP_INTEGRATED='1',GRASP_HEADLESS='0' if a.gui else '1',GRASP_GUI='1' if a.gui else '0',GRASP_NO_MISSION='1' if a.kind=='observation' else '0',GRASP_SETTLE_SIM_SECONDS='20',GRASP_SENSOR_COUNTER='1',OVERNIGHT_SKIP_OBSERVATION_IMAGES='1',GRASP_SESSION_POINTER=str(folder/'session.json'),KITCHEN_ABORT_FORBIDDEN='1',STAGE4_STATE_TRACE='1',QUINTIC_VALIDATE='1',PYTHONUNBUFFERED='1')
if a.kind!='baseline':env['KITCHEN_TARGET_CLASS']=mf['target_class']
if mf.get('container_contact_audit'):env['KITCHEN_CONTAINER_AUDIT']='1'
if mf.get('short_navigation_test'):env['GRASP_TRANSIT_TEST']='1'
if mf.get('release_object_pose'):env['KITCHEN_RELEASE_GOAL']=json.dumps(mf['release_object_pose'])
if 'initial_wrist1_expected' in mf:env['KITCHEN_EXPECT_WRIST1_INITIAL']=str(mf['initial_wrist1_expected'])
if a.kind=='observation':env['KITCHEN_PERCEPTION_ONLY']='1'
start=time.monotonic();stream=(folder/'driver.log').open('w');proc=subprocess.Popen([sys.executable,'-u',str(R/'tools/run_grasp_stage3.py'),'--allow-runtime-log-exceptions'],env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True);item.update(status='running',pid=proc.pid);save()
wrapper_error=None;gui_attempted=False;last_gui_audit=0.;last_resource_audit=0.;tracked_cpu={};resource_stream=(folder/'session_resources.jsonl').open('a')
try:
 while proc.poll() is None:
  if (folder/'session.json').exists():item['session']=json.load(open(folder/'session.json'))['session'];save()
  if a.attach_gui and item.get('session'):
   session=Path(item['session']);ready=session/'evaluation_readiness.json'
   if not gui_attempted and ready.exists() and json.load(open(ready)).get('ready'):
    gui_attempted=True
    try:subprocess.run([sys.executable,str(R/'tools/attach_three_object_gui.py'),'--session',str(session)],check=True,stdout=(folder/'gui_attach.log').open('w'),timeout=10)
    except (subprocess.SubprocessError,OSError) as ex:(folder/'gui_attach_failure.json').write_text(json.dumps({'error':str(ex),'physics_continues':True})+'\n')
   if gui_attempted and time.monotonic()-last_gui_audit>5:
    try:
     view=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True,timeout=3);windows=[x for x in view.stdout.splitlines() if 'Gazebo Sim' in x];details=[]
     for gui_window_line in windows:
      check=subprocess.run(['xwininfo','-id',gui_window_line.split()[0]],capture_output=True,text=True,timeout=3);details.append({'id':gui_window_line.split()[0],'viewable':'IsViewable' in check.stdout,'returncode':check.returncode})
     record={'wall':time.monotonic(),'windows':windows,'details':details,'returncode':view.returncode,'client_only':True}
    except (subprocess.SubprocessError,OSError) as ex:record={'wall':time.monotonic(),'error':str(ex),'physics_continues':True}
    with (folder/'gui_visibility.jsonl').open('a') as f:f.write(json.dumps(record)+'\n')
    (folder/'gui_window_audit.json').write_text(json.dumps(record,indent=2)+'\n');last_gui_audit=time.monotonic()
  if item.get('session') and time.monotonic()-last_resource_audit>5:
   measured=[];owned_log=str(Path(item['session'])/'ros')
   for candidate in psutil.process_iter(['pid','name','status']):
    try:
     if candidate.info['status']=='zombie' or candidate.environ().get('ROS_LOG_DIR')!=owned_log:continue
     handle=tracked_cpu.setdefault(candidate.pid,candidate);measured.append({'pid':candidate.pid,'name':candidate.name(),'cpu_percent':handle.cpu_percent(None),'rss_bytes':candidate.memory_info().rss,'threads':candidate.num_threads()})
    except(psutil.NoSuchProcess,psutil.AccessDenied):pass
   vm=psutil.virtual_memory();sample={'wall':time.monotonic(),'owned_processes':measured,'sum_owned_rss_bytes':sum(v['rss_bytes'] for v in measured),'available_bytes':vm.available,'total_wsl_bytes':vm.total,'swap_used_bytes':psutil.swap_memory().used,'cpu_percent_per_core':psutil.cpu_percent(percpu=True)};resource_stream.write(json.dumps(sample)+'\n');resource_stream.flush();last_resource_audit=time.monotonic()
  if time.monotonic()-start>a.seconds+100:proc.send_signal(signal.SIGTERM);break
  time.sleep(2)
 proc.wait(timeout=90)
except Exception as ex:
 import traceback
 wrapper_error={'type':type(ex).__name__,'message':str(ex),'traceback':traceback.format_exc()};(folder/'wrapper_error.json').write_text(json.dumps(wrapper_error,indent=2)+'\n')
finally:
 if proc.poll() is None:proc.send_signal(signal.SIGTERM);proc.wait(timeout=90)
 stream.close();resource_stream.close()
# A failed early launch can spawn a bridge after the child driver's last poll.
# Adopt ONLY processes carrying this exact unique session's ROS_LOG_DIR.
if item.get('session'):
 late=[]
 for candidate in psutil.process_iter(['pid','name','status']):
  try:
   if candidate.info['status']!='zombie' and candidate.environ().get('ROS_LOG_DIR')==str(Path(item['session'])/'ros'):late.append(candidate)
  except(psutil.NoSuchProcess,psutil.AccessDenied):pass
 record=[{'pid':p.pid,'name':p.name(),'ROS_LOG_DIR':p.environ().get('ROS_LOG_DIR')} for p in late]
 for p in late:
  try:p.send_signal(signal.SIGINT)
  except psutil.NoSuchProcess:pass
 _,alive=psutil.wait_procs(late,timeout=4)
 for p in alive:
  try:p.terminate()
  except psutil.NoSuchProcess:pass
 _,alive=psutil.wait_procs(alive,timeout=3)
 (folder/'late_owned_cleanup.json').write_text(json.dumps({'adopted':record,'remaining':[p.pid for p in alive],'ownership':'unique session ROS_LOG_DIR equality'},indent=2)+'\n')
item.update(wrapper_error=wrapper_error,status='finished',wall_seconds=time.monotonic()-start,driver_exit=proc.returncode)
if item.get('session'):
 s=Path(item['session']);item['driver_result']=json.load(open(s/'result.json')) if (s/'result.json').exists() else None;item['outcome']=json.load(open(s/'outcome.json')) if (s/'outcome.json').exists() else None
save();print(json.dumps(item,indent=2))
if wrapper_error:raise SystemExit(1)
