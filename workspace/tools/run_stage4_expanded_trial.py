#!/usr/bin/env python3
"""One bounded physical evaluation; incremental ledger, no automatic retry."""
import argparse,datetime,hashlib,json,os,signal,subprocess,time,sys
from pathlib import Path
import psutil,yaml,cv2,numpy as np
from stage3_durable_evidence import atomic_json
ROOT=Path(__file__).resolve().parents[1];os.chdir(ROOT)
p=argparse.ArgumentParser();p.add_argument('config',type=Path);p.add_argument('--allow-runtime-log-exceptions',action='store_true');p.add_argument('--window-start-utc',default='2026-10-25T19:03:58Z',help='Explicit start of an authorized bounded evaluation window; default is the original session, never auto-renewed');p.add_argument('--window-minutes',type=int,default=285);a=p.parse_args()
assert 1<=a.window_minutes<=285
window_start=datetime.datetime.fromisoformat(a.window_start_utc.replace('Z','+00:00'));assert window_start.tzinfo is not None
deadline=window_start.timestamp()+a.window_minutes*60
if not a.allow_runtime_log_exceptions:raise SystemExit('The inherited three narrowly scoped Gazebo runtime-log exceptions must be explicitly authorized.')
config=a.config.resolve();assert config.is_relative_to(ROOT);cfg=json.loads(config.read_text())
assert cfg['baseline_sha']=='a88eeadd3da5d4eb90e6f47534a00f24317a4203' and cfg['requested_class']=='yellow_cylinder'
assert cfg['method'] in ['baseline','yolo11'] and cfg['planner']=='navfn_astar'
assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='teng/stage4-evaluation'
assert subprocess.run(['git','merge-base','--is-ancestor',cfg['baseline_sha'],'HEAD']).returncode==0
assert not subprocess.check_output(['git','status','--porcelain','--','src','tools','config'],text=True).strip(),'Commit/freeze evaluation implementation before trial; only evidence/docs may change'
assert window_start.timestamp()<=time.time()<deadline, 'Authorized campaign window inactive or expired'
assert deadline-time.time()>cfg['timeout_wall_seconds']+100,'Insufficient authorized window for a bounded trial and cleanup'
for proc in psutil.process_iter(['pid','name','status']):
 if proc.info['name'] in ['gz','ruby','move_group','orchestrator_node'] and proc.info['status']!=psutil.STATUS_ZOMBIE:raise SystemExit('Existing simulation process '+str(proc.info))
ledger=ROOT/'docs/verification/stage4/expanded_20261026/trial_ledger_v2.json';rows=json.loads(ledger.read_text()) if ledger.exists() else []
assert len(rows)<24,'Expanded maximum24 full mission attempts'
assert not any(x['scenario_id']==cfg['id'] for x in rows),'Scenario already attempted; preserve result, explicitly justify a new repetition configuration'
uid=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+cfg['id'];folder=ROOT/'log/stage4/expanded_20261026'/uid;folder.mkdir(parents=True)
fixture=folder/'fixture';subprocess.run([sys.executable,str(ROOT/'tools/prepare_grasp_scene.py'),'--integration','--dx',str(cfg['dx']),'--dy',str(cfg['dy']),'--output',str(fixture)],check=True)
manifest=json.loads((fixture/'manifest.json').read_text());manifest.update(robot_spawn=cfg['robot_spawn'],method=cfg['method'],weights=str(ROOT/cfg['weights']) if cfg['weights'] else '',python_prefix=str(ROOT/'.venv-yolo/bin/python3') if cfg['method']=='yolo11' else '',stage4_scenario=cfg)
(fixture/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
params=yaml.safe_load((fixture/'nav2_params.yaml').read_text());params['amcl']['ros__parameters']['initial_pose'].update(x=cfg['robot_spawn'][0],y=cfg['robot_spawn'][1],yaw=cfg['robot_spawn'][5]);(fixture/'nav2_params.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
# Conservative navigation map footprint at initial spawn, independent of live control.
mapcfg=yaml.safe_load((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_stage1.yaml').read_text());image=cv2.imread(str(ROOT/'src/mobile_manipulator_gazebo/config'/mapcfg['image']),0);origin=np.array(mapcfg['origin'][:2]);res=mapcfg['resolution'];q=cfg['robot_spawn'][5];R=np.array([[np.cos(q),-np.sin(q)],[np.sin(q),np.cos(q)]]);pts=np.array([[x,y] for x in np.linspace(-.505,.505,30) for y in np.linspace(-.36,.36,20)])@R.T+cfg['robot_spawn'][:2];ij=np.floor((pts-origin)/res).astype(int);rr=image.shape[0]-1-ij[:,1];assert np.all(image[rr,ij[:,0]]>200),'Initial footprint intersects occupied/unknown map'
weights=ROOT/cfg['weights'] if cfg['weights'] else None
item={'trial_id':uid,'scenario_id':cfg['id'],'config':cfg,'folder':str(folder),'started_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'classification':'running','execution_window':{'start_utc':a.window_start_utc,'minutes':a.window_minutes,'deadline_epoch':deadline},'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'weights_sha256':hashlib.sha256(weights.read_bytes()).hexdigest() if weights else None,'last_phase':None}
rows.append(item);atomic_json(ledger,rows);atomic_json(folder/'configuration.json',item)
env=os.environ.copy();env.update(GRASP_CAMPAIGN='log/grasp_stage3/expanded_20261026',GRASP_OBSERVER='tools/observe_stage4_expanded.py',GRASP_GUI='0' if cfg['headless'] else '1',GRASP_HEADLESS='1' if cfg['headless'] else '0',GRASP_FOCUSED_RELEASE='0',GRASP_INTEGRATED='1',GRASP_NO_MISSION='0',GRASP_TREE='stage3_alignment_full.xml',GRASP_SCENE=str(fixture),GRASP_SECONDS=str(cfg['timeout_wall_seconds']),GRASP_SETTLE_SIM_SECONDS='25',GRASP_ADAPTER='NVIDIA',GRASP_RECORD_LAUNCH='stage4_recorded.launch.py',GRASP_SESSION_POINTER=str(folder/'session.json'),PYTHONUNBUFFERED='1')
start=time.monotonic();session=None
with (folder/'driver.log').open('w') as stream:
 proc=subprocess.Popen([sys.executable,'-u',str(ROOT/'tools/run_grasp_stage3.py'),'--allow-runtime-log-exceptions'],env=env,stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
 item.update(driver_pid=proc.pid,driver_create_time=psutil.Process(proc.pid).create_time());atomic_json(ledger,rows)
 try:
  last=None
  while proc.poll() is None:
   pointer=folder/'session.json'
   if pointer.exists():
    session=Path(json.loads(pointer.read_text())['session']);assert session.is_relative_to(ROOT)
    checkpoint=session/'journal_checkpoint.json'
    if checkpoint.exists():
     data=json.loads(checkpoint.read_text());f=data.get('last_feedback');phase=f['msg']['current_step'] if f else None
     item.update(last_phase=phase,last_sim=data.get('sim'),session=str(session));atomic_json(ledger,rows);atomic_json(folder/'checkpoint.json',item)
     if phase!=last:print(uid,phase,data.get('sim'),flush=True);last=phase
   if time.monotonic()-start>cfg['timeout_wall_seconds']+100 or time.time()>deadline:proc.send_signal(signal.SIGTERM);break
   time.sleep(2)
  proc.wait(timeout=75)
 except BaseException:
  if proc.poll() is None:proc.send_signal(signal.SIGTERM);proc.wait(timeout=75)
  raise
finally_code=proc.returncode;item.update(driver_returncode=finally_code,wall_seconds=time.monotonic()-start,finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
if session is None and (folder/'session.json').exists():session=Path(json.loads((folder/'session.json').read_text())['session']);item['session']=str(session)
item['classification']='incomplete';item['failure_signature']='startup_or_missing_evidence'
if session:
 outcome=json.loads((session/'outcome.json').read_text()) if (session/'outcome.json').exists() else {};item['outcome']=outcome
 if (session/'feedback.json').exists():
  f=json.loads((session/'feedback.json').read_text());item['last_phase']=f[-1]['msg']['current_step'] if f else None
 try:
  args=[sys.executable,str(ROOT/'tools/verify_stage3_end_to_end.py'),str(session),'--output',str(folder/'result.json')]+(['--allow-headless'] if cfg['headless'] else [])
  with (folder/'analysis.log').open('w') as log:r=subprocess.run(args,stdout=log,stderr=subprocess.STDOUT,timeout=90)
  if r.returncode==0:
   result=json.loads((folder/'result.json').read_text());durable=folder/'verified';durable.mkdir(exist_ok=False)
   for name in ['result.json','result_physical.json','result_nonfinger_contacts.json','event_timeline.json']:
    source=folder/name
    if source.exists():atomic_json(durable/name,json.loads(source.read_text()))
   item['analysis_result']=str(durable/'result.json');item['analysis_result_sha256']=hashlib.sha256((durable/'result.json').read_bytes()).hexdigest();item['checks']=result['checks'];item['classification']='success' if result['full_end_to_end_acceptance'] else 'failed';item['failed_checks']=[k for k,v in result['checks'].items() if not v]
 except Exception as e:item['analysis_error']=type(e).__name__+': '+str(e)
 action=(outcome.get('result') or {}).get('result',{});item['failure_signature']=action.get('failure_reason') or (','.join(item.get('failed_checks',[])) or 'missing_final_result')
item['infrastructure_fault']=bool(item['classification']=='incomplete' or (session and (session/'crash_stop.json').exists()) or not outcome.get('goal_sent',False))
atomic_json(folder/'trial_result.json',item);atomic_json(ledger,rows)
print(json.dumps(item,indent=2),flush=True)
