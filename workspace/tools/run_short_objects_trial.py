#!/usr/bin/env python3
"""One bounded task-owned trial; ledger, exact artifacts, no autonomous loop."""
import argparse,datetime,hashlib,json,os,signal,subprocess,sys,time
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_execution_20261027';L=D/'trials.json'
p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--kind',choices=['baseline','observation','pick','transport','placement','local','mission'],required=True);p.add_argument('--fixture',type=Path,required=True);p.add_argument('--seconds',type=int,default=650);p.add_argument('--gui',action='store_true');a=p.parse_args();assert 60<=a.seconds<=900
window=json.load(open(D/'window.json'));assert time.time()+a.seconds+90<window['deadline_epoch'];assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='teng/kitchen-objects-quintic';rows=json.load(open(L));assert not any(v['id']==a.id for v in rows);complete=a.kind in ['baseline','mission'];assert (sum(v['kind']=='baseline' for v in rows)<1 if a.kind=='baseline' else sum(v['kind']=='mission' for v in rows)<4) if complete else sum(v['kind'] not in ['baseline','mission'] for v in rows)<10
for proc in psutil.process_iter(['pid','name','status']):
 assert proc.info['name'] not in ['gz','move_group','orchestrator_node','parameter_bridge'] or proc.info['status']=='zombie','Existing ROS/Gazebo; no duplicate launch'
from ament_index_python.packages import get_package_prefix
prefix=get_package_prefix('pick_place_orchestrator');assert Path(prefix).resolve()==R/'install/kitchen_objects_quintic/pick_place_orchestrator';import perception_stage2
assert Path(perception_stage2.__file__).resolve().is_relative_to(R/'install/kitchen_objects_quintic')
fixture=a.fixture.resolve();assert fixture.is_relative_to(R);mf=json.load(open(fixture/'manifest.json'));
if a.kind in ['pick','transport','local']:
 expected=dict(zip(['ur5e_'+n+'_joint' for n in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']],[-2.331879,-2.865288,1.990366,-2.966671,.611082,1.570796]));assert all(abs(float(mf.get('initial_arm',{}).get(k,999))-v)<1e-5 for k,v in expected.items()),'Focused test requires explicit active-observation initial fixture'
if a.kind=='placement':assert mf.get('mode')=='focused_top_placement' and mf.get('grasp_style')=='top'
folder=R/'log/kitchen_objects_execution_20261027'/a.id;folder.mkdir(exist_ok=False);sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();tree={'baseline':'v2_checked_withdraw_full.xml','observation':'kitchen_objects_pick.xml','pick':'kitchen_objects_pick.xml','transport':'kitchen_objects_transport.xml','placement':'kitchen_objects_place_top.xml','local':'kitchen_objects_local.xml','mission':'kitchen_objects_full.xml'}[a.kind]
item={'id':a.id,'kind':a.kind,'utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'fixture':str(fixture),'tree':tree,'folder':str(folder),'prefix':prefix,'binary_sha256':sha(Path(prefix)/'lib/pick_place_orchestrator/orchestrator_node'),'behavior_library_sha256':sha(Path(prefix)/'lib/libpick_place_orchestrator_lib.so'),'ld_library_path':os.environ.get('LD_LIBRARY_PATH',''),'tree_sha256':sha(Path(prefix)/'share/pick_place_orchestrator/behavior_trees'/tree),'fixture_sha256':{n:sha(fixture/n) for n in ['manifest.json','world.sdf','robot.urdf']},'status':'starting'};rows.append(item)
def save():tmp=L.with_suffix('.tmp');tmp.write_text(json.dumps(rows,indent=2)+'\n');tmp.replace(L);(folder/'trial.json').write_text(json.dumps(item,indent=2)+'\n')
save();env=os.environ.copy();env.pop('KITCHEN_TARGET_CLASS',None);env.update(GRASP_ADAPTER='NVIDIA',GRASP_CAMPAIGN='log/grasp_stage3/kitchen_objects_execution_20261027',GRASP_SCENE=str(fixture),GRASP_SECONDS=str(a.seconds),GRASP_RECORD_LAUNCH='stage4_fast_recorded.launch.py' if a.kind=='baseline' else 'kitchen_objects_recorded.launch.py',GRASP_OBSERVER='tools/observe_overnight.py',GRASP_TREE=tree,GRASP_INTEGRATED='1',GRASP_HEADLESS='0' if a.gui else '1',GRASP_GUI='1' if a.gui else '0',GRASP_NO_MISSION='1' if a.kind=='observation' else '0',GRASP_SETTLE_SIM_SECONDS='20',GRASP_SENSOR_COUNTER='1',OVERNIGHT_SKIP_OBSERVATION_IMAGES='1',GRASP_SESSION_POINTER=str(folder/'session.json'),STAGE4_STATE_TRACE='1',QUINTIC_VALIDATE='1',PYTHONUNBUFFERED='1')
if a.kind!='baseline':env['KITCHEN_TARGET_CLASS']=mf['target_class']
if a.kind=='observation':env['KITCHEN_PERCEPTION_ONLY']='1'
start=time.monotonic();stream=(folder/'driver.log').open('w');proc=subprocess.Popen([sys.executable,'-u',str(R/'tools/run_grasp_stage3.py'),'--allow-runtime-log-exceptions'],env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True);item.update(status='running',pid=proc.pid);save()
try:
 while proc.poll() is None:
  if (folder/'session.json').exists():item['session']=json.load(open(folder/'session.json'))['session'];save()
  if time.monotonic()-start>a.seconds+100:proc.send_signal(signal.SIGTERM);break
  time.sleep(2)
 proc.wait(timeout=90)
finally:
 if proc.poll() is None:proc.send_signal(signal.SIGTERM);proc.wait(timeout=90)
 stream.close()
item.update(status='finished',wall_seconds=time.monotonic()-start,driver_exit=proc.returncode)
if item.get('session'):
 s=Path(item['session']);item['driver_result']=json.load(open(s/'result.json')) if (s/'result.json').exists() else None;item['outcome']=json.load(open(s/'outcome.json')) if (s/'outcome.json').exists() else None
save();print(json.dumps(item,indent=2))
