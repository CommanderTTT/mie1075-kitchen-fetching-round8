#!/usr/bin/env python3
"""One bounded reproducible requested-class fetch from documented initial pose.
No loops/retries, no simulator-truth control. Formal campaign uses its own ledger.
Source the documented overlays first. GUI is client-only after server readiness.
"""
import argparse,datetime,json,os,signal,subprocess,sys,time
from pathlib import Path
import psutil
from ament_index_python.packages import get_package_prefix
R=Path(__file__).resolve().parents[1];D=Path(os.environ.get('THREE_OBJECT_EVIDENCE_ROOT',str(R/'docs/verification/three_object_completion_20261028'))).resolve();p=argparse.ArgumentParser();p.add_argument('--target',choices=['mustard_bottle','salt_jar','tea_box'],required=True);p.add_argument('--arrangement',choices=['A','B'],required=True);p.add_argument('--gui',action='store_true');p.add_argument('--seconds',type=int,default=850);p.add_argument('--mode',choices=['mission','perception','pickup','carry','local-delivery'],default='mission');p.add_argument('--headless',action='store_true');p.add_argument('--output',type=Path);p.add_argument('--campaign-dir',type=Path);p.add_argument('--fixture',type=Path);p.add_argument('--repetition',type=int,default=0);a=p.parse_args();assert 60<=a.seconds<=900 and not(a.gui and a.headless)
assert Path(get_package_prefix('pick_place_orchestrator')).resolve()==R/os.environ.get('THREE_OBJECT_INSTALL_BASE','install/three_object_completion')/'pick_place_orchestrator'
if a.campaign_dir is None and os.environ.get('THREE_OBJECT_EVIDENCE_ROOT'):
 current=Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);session=current/'SESSION.json'
 if session.exists() and json.load(open(session)).get('status')=='active' and 'three_object_closeout' in str(current):a.campaign_dir=current
if a.campaign_dir:
 campaign=a.campaign_dir.resolve();assert campaign.is_relative_to(R/'docs/verification/three_object_closeout') and (campaign/'SESSION.json').exists()
 logroot=Path(os.environ.get('THREE_OBJECT_LOG_ROOT',str(R/'log/three_object_closeout'))).resolve();output=a.output.resolve() if a.output else logroot/('fetch_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+a.target+'_'+a.arrangement);assert output.is_relative_to(R/'log') and not output.exists();output.parent.mkdir(parents=True,exist_ok=True)
 fixture=a.fixture.resolve() if a.fixture else output.with_name(output.name+'_fixture')
 if not a.fixture:
  prepare_mode={'mission':'mission','perception':'observation','pickup':'pick','carry':'transport','local-delivery':'transport'}[a.mode];subprocess.run([sys.executable,str(R/'tools/prepare_three_object_scene.py'),'--output',str(fixture),'--target',a.target,'--arrangement',a.arrangement,'--mode',prepare_mode],check=True)
  if a.mode in ['pickup','carry','local-delivery']:
   mf=json.load(open(fixture/'manifest.json'));mf['test_tree']={'pickup':'kitchen_objects_three_pick.xml','carry':'kitchen_objects_three_transport.xml','local-delivery':'kitchen_objects_three_local_delivery.xml'}[a.mode];(fixture/'manifest.json').write_text(json.dumps(mf,indent=2)+'\n')
 mf=json.load(open(fixture/'manifest.json'));assert mf['target_class']==a.target and mf['arrangement']==a.arrangement
 env=os.environ.copy();env.update(THREE_OBJECT_EVIDENCE_ROOT=str(campaign),THREE_OBJECT_LOG_ROOT=str(output.parent));kind={'mission':'mission','perception':'observation','pickup':'pick','carry':'transport','local-delivery':'transport'}[a.mode];cmd=[sys.executable,str(R/'tools/run_three_object_trial.py'),'--id',output.name,'--kind',kind,'--fixture',str(fixture),'--seconds',str(a.seconds),'--repetition',str(a.repetition)]
 if a.gui:cmd.append('--attach-gui')
 print('THREE_OBJECT_BEGIN',a.mode,a.target,a.arrangement,'evidence',output,flush=True)
 with output.with_name(output.name+'_entry_runner.log').open('w') as f:code=subprocess.run(cmd,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
 if code:raise SystemExit(code)
 if a.mode=='mission':
  with output.with_name(output.name+'_entry_verify.log').open('w') as f:subprocess.run([sys.executable,str(R/'tools/verify_three_object_mission.py'),'--id',output.name],env=env,stdout=f,stderr=subprocess.STDOUT,check=True)
  accepted=json.load(open(campaign/output.name/'full_acceptance.json'))['three_object_initial_point_acceptance'];print('THREE_OBJECT_FULL_ACCEPTANCE',accepted,flush=True);raise SystemExit(0 if accepted else 2)
 print('THREE_OBJECT_FOCUSED_FINISHED: verify saved physical/perception results; not a full mission',flush=True);raise SystemExit(0)
assert a.mode=='mission','Focused modes require --campaign-dir so initialization and evidence are explicit'
window=json.load(open(D/'SESSION.json'))
if window.get('status')=='active':assert time.time()+a.seconds+90<window.get('trial_cleanup_deadline_epoch',window['deadline_epoch']) and time.time()<window['last_experiment_start_epoch'],'Current autonomous session deadline reached'
idle=json.loads(subprocess.check_output([sys.executable,str(R/'tools/check_simulation_idle_v2.py')],text=True));assert idle['simulation_idle'],'Existing simulation: refusing duplicate'
folder=a.output.resolve() if a.output else R/'log/three_object_completion'/('manual_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+a.target+'_'+a.arrangement);assert folder.is_relative_to(R/'log') and not folder.exists();folder.parent.mkdir(parents=True,exist_ok=True);folder.mkdir();fixture=folder/'fixture';subprocess.run([sys.executable,str(R/'tools/prepare_three_object_scene.py'),'--output',str(fixture),'--target',a.target,'--arrangement',a.arrangement,'--mode','mission'],check=True);mf=json.load(open(fixture/'manifest.json'));assert mf['formal_acceptance_eligible'] and mf['robot_spawn']==[-4.,0.,.15,0.,0.,0.]
env=os.environ.copy();
if window.get('status')=='active' and 'three_object_closeout' in str(D):env['GRASP_AUTH_SESSION']=str(D/'SESSION.json')
env.update(THREE_OBJECT_COHORT='1',THREE_OBJECT_INITIAL_REQUEST='1',THREE_OBJECT_CHECKPOINT_ROUTE='1',GRASP_ADAPTER='NVIDIA',GRASP_CAMPAIGN='log/grasp_stage3/manual_'+folder.name,GRASP_SCENE=str(fixture),GRASP_SECONDS=str(a.seconds),GRASP_RECORD_LAUNCH='kitchen_objects_recorded.launch.py',GRASP_OBSERVER='tools/observe_overnight.py',GRASP_TREE=mf['mission_tree'],GRASP_INTEGRATED='1',GRASP_HEADLESS='1',GRASP_GUI='0',GRASP_NO_MISSION='0',GRASP_SETTLE_SIM_SECONDS='20',GRASP_SENSOR_COUNTER='1',OVERNIGHT_SKIP_OBSERVATION_IMAGES='1',GRASP_SESSION_POINTER=str(folder/'session.json'),KITCHEN_ABORT_FORBIDDEN='1',STAGE4_STATE_TRACE='1',QUINTIC_VALIDATE='1',PYTHONUNBUFFERED='1',KITCHEN_TARGET_CLASS=a.target,KITCHEN_CONTAINER_AUDIT='1',KITCHEN_RELEASE_GOAL=json.dumps(mf['release_object_pose']))
(folder/'invocation.json').write_text(json.dumps({'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'target':a.target,'arrangement':a.arrangement,'fixture':str(fixture),'scope':'one manual complete fetching run; separate from frozen formal ledger'},indent=2)+'\n');print('THREE_OBJECT_FETCH_EVIDENCE',folder,flush=True)
proc=subprocess.Popen([sys.executable,'-u',str(R/'tools/run_grasp_stage3.py'),'--allow-runtime-log-exceptions'],env=env,stdout=(folder/'driver.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True);start=time.monotonic();session=None;attached=False
try:
 while proc.poll() is None:
  if (folder/'session.json').exists():session=Path(json.load(open(folder/'session.json'))['session'])
  if a.gui and session and not attached and (session/'evaluation_readiness.json').exists() and json.load(open(session/'evaluation_readiness.json')).get('ready'):
   attached=True;subprocess.run([sys.executable,str(R/'tools/attach_three_object_gui.py'),'--session',str(session)],check=False,timeout=10)
  if time.monotonic()-start>a.seconds+100:proc.send_signal(signal.SIGTERM);break
  time.sleep(2)
 proc.wait(timeout=90)
finally:
 if proc.poll() is None:proc.send_signal(signal.SIGTERM);proc.wait(timeout=90)
 if session:
  owned=[]
  for child in psutil.process_iter(['status']):
   try:
    if child.info['status']!='zombie' and child.environ().get('ROS_LOG_DIR')==str(session/'ros'):owned.append(child)
   except(psutil.NoSuchProcess,psutil.AccessDenied):pass
  for child in owned:
   try:child.send_signal(signal.SIGINT)
   except psutil.NoSuchProcess:pass
  _,alive=psutil.wait_procs(owned,timeout=4)
  for child in alive:
   try:child.terminate()
   except psutil.NoSuchProcess:pass
  _,alive=psutil.wait_procs(alive,timeout=3);(folder/'cleanup.json').write_text(json.dumps({'owned_pids':[x.pid for x in owned],'remaining':[x.pid for x in alive]},indent=2)+'\n')
print('Driver exit',proc.returncode,'physical outcome must be independently verified in',session)
