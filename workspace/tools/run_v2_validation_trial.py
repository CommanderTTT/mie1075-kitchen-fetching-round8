#!/usr/bin/env python3
"""One explicitly selected bounded v2 experiment. Never loops or resets live servers."""
import argparse,datetime,json,os,subprocess,sys,time,hashlib,signal
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];os.chdir(R);D=R/'docs/verification/stage4/v2_validation_20261027';L=D/'trials.json'
p=argparse.ArgumentParser();p.add_argument('--id',required=True);p.add_argument('--kind',choices=['static','observation','pick','transport','release','mission'],required=True);p.add_argument('--profile',choices=['original','v2'],default='original');p.add_argument('--rtf',type=float,choices=[1.,1.5,2.],default=1.);p.add_argument('--tree');p.add_argument('--fixture',type=Path);p.add_argument('--seconds',type=int,default=600);p.add_argument('--gui',action='store_true');p.add_argument('--analytic-laser',action='store_true');p.add_argument('--safe-docking',action='store_true',help='Same improved docking guards with original physics/sensors for matched A/B');a=p.parse_args();assert not a.safe_docking or a.profile=='original';assert 60<=a.seconds<=900
window=json.load(open(D/'window.json'));assert not window.get('no_new_gazebo',False),'This overnight Gazebo campaign is closed; preserve its fixed budget and evidence';assert time.time()+a.seconds+120<window['deadline_epoch'],'Insufficient fixed task window';assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='teng/v2-validation-20261027';rows=json.load(open(L)) if L.exists() else [];assert not any(x['id']==a.id for x in rows);assert sum(x['kind']=='mission' for x in rows)<6 if a.kind=='mission' else (sum(x['kind'] in ['observation','pick','transport','release'] for x in rows)<16 if a.kind!='static' else sum(x['kind']=='static' for x in rows)<5)
for proc in psutil.process_iter(['pid','name','status']):
 if proc.info['name'] in ['ruby','gz','move_group','orchestrator_node'] and proc.info['status']!='zombie':raise RuntimeError('Existing simulation '+str(proc.info))
from ament_index_python.packages import get_package_prefix
active_prefixes={name:get_package_prefix(name) for name in ['pick_place_orchestrator','perception_stage2','mobile_manipulator_nav','mobile_manipulator_gazebo']}
assert all(Path(p).resolve().is_relative_to(R) for p in active_prefixes.values()),'Unexpected workspace overlay'
folder=R/'log/stage4/v2_validation_20261027'/a.id;folder.mkdir(parents=True,exist_ok=False)
if a.fixture:
 fixture=a.fixture.resolve();assert fixture.is_relative_to(R)
else:
 fixture=folder/'fixture';subprocess.run([sys.executable,'tools/prepare_overnight_profile.py','--output',str(fixture),'--rtf',str(a.rtf)]+(['--clock-hz','200'] if a.profile=='v3' else [])+(['--release'] if a.kind=='release' else []),check=True) if a.profile in ['v2','v3'] else subprocess.run([sys.executable,'tools/prepare_stage4_performance.py','--output',str(fixture),'--profile',a.profile,'--rtf',str(a.rtf)]+(['--release'] if a.kind=='release' else []),check=True)
metadata=json.load(open(fixture/'manifest.json'));perf=metadata.get('performance',{});
if a.analytic_laser:
 if a.fixture is not None:assert perf.get('analytic_scan_jacobian') is True,'Never mutate a reused fixture'
 else:
  perf['analytic_scan_jacobian']=True;metadata['performance']=perf;(fixture/'manifest.json').write_text(json.dumps(metadata,indent=2)+'\n')
assert perf.get('requested_rtf')==a.rtf,'Fixture real-time target differs from trial label'
assert perf.get('profile')==('fast' if a.profile in ['fast','v2','v3'] else 'original'),'Fixture/profile mismatch'
if a.profile=='v3':assert perf.get('ros_clock_publish_hz')==200
tree=a.tree or {'observation':'overnight_openview_probe.xml','mission':'stage3_alignment_full.xml','transport':'stage3_alignment_transport.xml','pick':'stage3_alignment_pick.xml','release':'stage3_alignment_release.xml','static':'stage3_alignment_full.xml'}[a.kind]
if a.kind=='observation':
 import xml.etree.ElementTree as E
 from ament_index_python.packages import get_package_share_directory
 tags={x.tag for x in E.parse(Path(get_package_share_directory('pick_place_orchestrator'))/'behavior_trees'/tree).iter()}
 assert not tags.intersection({'MoveArm','NavigateToPose','PlanGrasp','AttachPayload','PlanPlace'}),'Observation-only tree contains forbidden mission movement'
# Validate installed allowlist before launching any processes.
import ast
launch_source=Path(active_prefixes['pick_place_orchestrator'])/'share/pick_place_orchestrator/launch/stage3_orchestrator.launch.py'
options=[]
for call in ast.walk(ast.parse(launch_source.read_text())):
 if isinstance(call,ast.Call) and call.args and isinstance(call.args[0],ast.Constant) and call.args[0].value=='tree':
  for keyword in call.keywords:
   if keyword.arg=='choices':options=ast.literal_eval(keyword.value)
assert tree in options,'Tree absent from installed launch choices; no runtime launched'
import xml.etree.ElementTree as ET
bt_tags={element.tag for element in ET.parse(Path(active_prefixes['pick_place_orchestrator'])/'share/pick_place_orchestrator/behavior_trees'/tree).iter()}
if a.kind in ['pick','transport']:assert not bt_tags.intersection({'PlanPlace','DetachPayload'}),'Partial test tree would perform delivery outside selected budget category'
if a.kind=='release':assert 'NavigateToPose' not in bt_tags,'Focused release must not run navigation'
item={'id':a.id,'kind':a.kind,'profile':a.profile,'requested_rtf':a.rtf,'safe_docking':bool(a.safe_docking or a.profile in ['v2','v3']),'analytic_laser':bool(perf.get('analytic_scan_jacobian',False)),'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'tree':tree,'fixture':str(fixture),'folder':str(folder),'status':'running','utc':datetime.datetime.now(datetime.timezone.utc).isoformat()};
from ament_index_python.packages import get_package_prefix
item['artifact_prefixes']=active_prefixes
import perception_stage2.docking as active_docking
item['docking_module']={'path':active_docking.__file__,'sha256':hashlib.sha256(Path(active_docking.__file__).read_bytes()).hexdigest()}
if a.profile=='v3':item['clock_relay_sha256']=hashlib.sha256((R/'build/overnight_clock/overnight_clock_bridge').read_bytes()).hexdigest()
exe=Path(item['artifact_prefixes']['pick_place_orchestrator'])/'lib/pick_place_orchestrator/orchestrator_node';item['orchestrator_binary_sha256']=hashlib.sha256(exe.read_bytes()).hexdigest();item['behavior_tree_sha256']=hashlib.sha256((Path(active_prefixes['pick_place_orchestrator'])/'share/pick_place_orchestrator/behavior_trees'/tree).read_bytes()).hexdigest();item['fixture_sha256']={name:hashlib.sha256((fixture/name).read_bytes()).hexdigest() for name in ['world.sdf','robot.urdf','manifest.json']}
rows.append(item)
def checkpoint():
 tmp=L.with_suffix('.tmp');tmp.write_text(json.dumps(rows,indent=2)+'\n');tmp.replace(L)
 (folder/'trial.json').write_text(json.dumps(item,indent=2)+'\n')
checkpoint();env=os.environ.copy();env.update(STAGE4_STATE_TRACE='1',GRASP_CAMPAIGN='log/grasp_stage3/v2_validation_20261027',GRASP_SCENE=str(fixture),GRASP_SECONDS=str(a.seconds),PERF_SECONDS='65',GRASP_SENSOR_COUNTER='0' if a.kind=='static' else '1',GRASP_DDS_TRANSPORT='UDPv4',GRASP_INTEGRATED='1' if a.kind in ['mission','transport','static','observation','pick'] else '0',GRASP_FOCUSED_RELEASE='1' if a.kind=='release' else '0',GRASP_NO_MISSION='1' if a.kind=='static' else '0',GRASP_GUI='1' if a.gui else '0',GRASP_HEADLESS='0' if a.gui else '1',GRASP_TRANSIT_TEST='0',GRASP_TREE=tree,GRASP_RECORD_LAUNCH='overnight_v3_recorded.launch.py' if a.profile=='v3' else 'stage4_fast_recorded.launch.py' if a.profile in ['fast','v2','v3'] else 'overnight_original_recorded.launch.py' if a.safe_docking else 'stage4_recorded.launch.py',GRASP_OBSERVER='tools/profile_stage4_observer.py' if a.kind=='static' else ('tools/observe_overnight.py' if a.profile in ['v2','v3'] else 'tools/observe_stage4_expanded.py'),GRASP_ADAPTER='NVIDIA',GRASP_SETTLE_SIM_SECONDS='25' if a.kind in ['mission','release'] else '5',GRASP_SESSION_POINTER=str(folder/'session.json'),PYTHONUNBUFFERED='1');env['OVERNIGHT_SKIP_OBSERVATION_IMAGES']='1' if a.profile in ['fast','v2','v3'] else '0'
start=time.monotonic()
with (folder/'driver.log').open('w') as stream:
 driver=subprocess.Popen([sys.executable,'-u','tools/run_grasp_stage3.py','--allow-runtime-log-exceptions'],env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True);item['pid']=driver.pid;checkpoint();ticks=Path(f'/proc/{driver.pid}/stat').read_text().rsplit(')',1)[1].split()[19];sample=subprocess.Popen([sys.executable,'tools/profile_v2_validation_processes.py','--pid',str(driver.pid),'--start-ticks',ticks,'--output',str(folder/'process_profile.json')],stdout=(folder/'sampler.log').open('w'),stderr=subprocess.STDOUT)
 try:
  while driver.poll() is None:
   pointer=folder/'session.json'
   if pointer.exists():
    session=Path(json.load(open(pointer))['session']);item['session']=str(session);checkpoint();jp=session/'journal_checkpoint.json'
    if jp.exists():item['progress']=json.load(open(jp));checkpoint()
   if time.time()>=window['deadline_epoch'] or time.monotonic()-start>a.seconds+90:driver.send_signal(signal.SIGTERM);break
   time.sleep(2)
  driver.wait(timeout=90)
 finally:
  if driver.poll() is None:driver.send_signal(signal.SIGTERM);driver.wait(timeout=90)
  if sample.poll() is None:sample.terminate();sample.wait(timeout=8)
item.update(driver_exit=driver.returncode,wall_seconds=time.monotonic()-start,status='finished')
if item.get('session'):
 session=Path(item['session']);item['outcome']=json.load(open(session/'outcome.json')) if (session/'outcome.json').exists() else None
 if a.kind=='mission':
  with (folder/'analysis.log').open('w') as f:code=subprocess.run([sys.executable,'tools/verify_stage3_end_to_end.py',str(session),'--output',str(folder/'result.json')]+([] if a.gui else ['--allow-headless']),stdout=f,stderr=subprocess.STDOUT).returncode
  item['analysis_exit']=code
  if code==0:item['acceptance']=json.load(open(folder/'result.json'))['full_end_to_end_acceptance']
checkpoint();print(json.dumps(item,indent=2),flush=True)
