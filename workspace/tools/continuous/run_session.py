"""Bounded Stage 3 test driver: plan-only by default, physical motion for
GRASP_TREE=stage3_pick.xml, navigation/delivery for GRASP_INTEGRATED=1.
Automatically sends one explicitly selected test goal; truth is evaluation-only.
HOME unchanged; only named Gazebo runtime-log exceptions; own-process cleanup.
"""
from pathlib import Path
import os,sys,json,datetime,time,subprocess,signal,uuid,random,hashlib,shutil
import psutil
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from stage3_durable_evidence import atomic_json
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'log/grasp_stage3/runtime'
BASE.mkdir(parents=True,exist_ok=True)
GZ=Path.home()/'.gz'
FIXED=[GZ/'auto_default.log',GZ/'rendering/ogre2.log']
if '--allow-runtime-log-exceptions' not in sys.argv:
 raise SystemExit('Permission required only for '+', '.join(map(str,FIXED))+' and one new '+str(GZ/'sim/log/<session-timestamp>/server_console.log')+'; no launch performed.')
seconds=int(os.environ.get('GRASP_SECONDS','100'));assert 20<=seconds<=3600
adapter=os.environ.get('GRASP_ADAPTER','AMD');assert adapter in ['AMD','NVIDIA']
campaign=(ROOT/os.environ.get('GRASP_CAMPAIGN','log/grasp_stage3/intensive_20261023')).resolve();assert campaign.is_relative_to(ROOT/'log/grasp_stage3');campaign.mkdir(exist_ok=True)
previous=json.loads((campaign/'budget.json').read_text()) if (campaign/'budget.json').exists() else []
task_file=Path(os.environ.get('CONTINUOUS_SESSION_FILE',str(ROOT/'log/continuous_stove_delivery/current.json'))).resolve();assert task_file.is_relative_to(ROOT/'log');task_window=json.loads(task_file.read_text());assert task_window['status']=='active';finish_by=task_window.get('last_trial_finish_epoch',task_window.get('last_launch_epoch'));assert finish_by is not None and time.time()+seconds+90<finish_by,'Fixed task deadline reached'
assert Path.cwd().resolve()==ROOT
original_home=os.environ['HOME']
for p in [GZ,GZ/'rendering',GZ/'sim/log',GZ/'sim/8/gui.config',GZ/'sim/8/server.config',*FIXED]:
 assert p.exists() and p.resolve()==p, f'Unexpected missing/symlink path: {p}'
for p in [*FIXED,GZ/'sim/log']:
 assert os.access(p,os.W_OK),f'Approved execution still cannot write runtime log: {p}'
assert BASE.resolve().is_relative_to(ROOT)
out=BASE/('session_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir()
def inventory():
 return {str(p):{'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'size':p.stat().st_size,'mtime_ns':p.stat().st_mtime_ns} for p in GZ.rglob('*') if p.is_file()}
def write(name,data):atomic_json(out/name,data)
if os.environ.get('GRASP_SESSION_POINTER'):atomic_json(os.environ['GRASP_SESSION_POINTER'],{'session':str(out),'driver_pid':os.getpid()})
before=inventory();write('external_before.json',before)
for p in FIXED:
 q=out/'previous_logs'/p.relative_to(GZ);q.parent.mkdir(parents=True,exist_ok=True);q.write_bytes(p.read_bytes())
env=os.environ.copy()
for key,sub in [('ROS_LOG_DIR','ros'),('ROS_HOME','ros_home'),('GZ_LOG_PATH','common_logs'),('XDG_CACHE_HOME','cache'),('XDG_CONFIG_HOME','config'),('TMPDIR','tmp'),('XDG_RUNTIME_DIR','runtime')]:
 p=out/sub;p.mkdir(mode=0o700);assert p.resolve().is_relative_to(ROOT);env[key]=str(p)
# Explicit supported server-config path: reuse existing settings, copy into dev.
server=out/'server.config';server.write_bytes((GZ/'sim/8/server.config').read_bytes())
dds_transport=os.environ.get('GRASP_DDS_TRANSPORT','UDPv4');assert dds_transport in ['UDPv4','DEFAULT']
env.update(GZ_SIM_SERVER_CONFIG_PATH=str(server),ROS_DOMAIN_ID=str(random.randint(140,199)),GZ_PARTITION='kitchen_view_'+uuid.uuid4().hex,FASTDDS_BUILTIN_TRANSPORTS=dds_transport,GALLIUM_DRIVER='d3d12',MESA_D3D12_DEFAULT_ADAPTER_NAME=adapter,QT_QPA_PLATFORM='xcb',PYTHONDONTWRITEBYTECODE='1')
assert env['HOME']==original_home
write('environment.json',{k:env[k] for k in ['FASTDDS_BUILTIN_TRANSPORTS','HOME','ROS_LOG_DIR','ROS_HOME','GZ_LOG_PATH','GZ_SIM_SERVER_CONFIG_PATH','XDG_CACHE_HOME','XDG_CONFIG_HOME','XDG_RUNTIME_DIR','TMPDIR','ROS_DOMAIN_ID','GZ_PARTITION','GALLIUM_DRIVER','MESA_D3D12_DEFAULT_ADAPTER_NAME','QT_QPA_PLATFORM']})
# Only renderer preflight, no repeated sensor/map/collision verification.
with (out/'renderer.log').open('w') as f:
 probe=subprocess.run(['python3',str(ROOT/'tools/probe_renderer.py')],env=env,stdout=f,stderr=subprocess.STDOUT,timeout=12)
assert probe.returncode==0 and ('D3D12 ('+adapter) in (out/'renderer.log').read_text(),'AMD renderer unavailable; refusing viewing launch'
code="import rclpy,time; rclpy.init(); n=rclpy.create_node('view_domain_probe'); t=time.monotonic(); exec('while time.monotonic()-t<2: rclpy.spin_once(n,timeout_sec=.1)'); others=[s for s in n.get_node_names() if s!='view_domain_probe']; print(others); n.destroy_node(); rclpy.shutdown(); raise SystemExit(bool(others))"
with (out/'domain.log').open('w') as f:probe=subprocess.run(['python3','-c',code],env=env,stdout=f,stderr=subprocess.STDOUT,timeout=8)
assert probe.returncode==0,'Domain occupied; no launch'
stream=(out/'startup.log').open('w');owned={};start=time.monotonic();ready=False;resources=[];last_resource=0;last_gpu=0;gpu=''
psutil.cpu_percent()
scene=Path(os.environ['GRASP_SCENE']).resolve();assert scene.is_relative_to(ROOT)
shutil.copy2(scene/'manifest.json',out/'manifest.json')
shutil.copy2(scene/'robot.urdf',out/'robot.urdf')
if (scene/'nav2_params.yaml').exists():shutil.copy2(scene/'nav2_params.yaml',out/'nav2_params.yaml')
source_paths=sorted(set(subprocess.check_output(['git','ls-files','src','tools'],text=True).splitlines()+subprocess.check_output(['git','ls-files','--others','--exclude-standard','src','tools'],text=True).splitlines()))
write('source_snapshot.json',{'head':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'sha256':{name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in source_paths if name.startswith(('src/','tools/')) and (ROOT/name).is_file() and (ROOT/name).suffix in ['.py','.cpp','.hpp','.h','.xml','.yaml','.yml','.srdf','.xacro','.json']}})
env['PERCEPTION_EVIDENCE']=str(out)
env['YOLO_CONFIG_DIR']=str(out/'yolo_config')
env['GRASP_EVIDENCE']=str(out)
focused=os.environ.get('GRASP_FOCUSED_RELEASE')=='1'
gui_requested=(focused and os.environ.get('GRASP_HEADLESS')!='1') or os.environ.get('GRASP_GUI')=='1'
interrupted_signal=None
closing=False
deferred_shutdown_signals=[]
def stop_on_signal(number,frame):
 global interrupted_signal
 if closing:
  deferred_shutdown_signals.append(number)
  return
 interrupted_signal=number
 raise KeyboardInterrupt
for sig in (signal.SIGTERM,signal.SIGINT):
 signal.signal(sig,stop_on_signal)
launcher=subprocess.Popen(['ros2','launch',os.environ.get('GRASP_LAUNCH_PACKAGE','pick_place_orchestrator'),os.environ.get('GRASP_RECORD_LAUNCH','stage3_recorded.launch.py'),'mode:='+('release' if focused else ('delivery' if os.environ.get('GRASP_INTEGRATED')=='1' else 'grasp')),'scene_dir:='+str(scene),'tree:='+os.environ.get('GRASP_TREE','stage3_release.xml' if focused else ('stage3_delivery.xml' if os.environ.get('GRASP_INTEGRATED')=='1' else 'stage3_plan.xml')),'capture_dir:='+str(out/'frames'),'headless:='+('false' if gui_requested else 'true'),'release_view:='+os.environ.get('GRASP_RELEASE_VIEW','overview')],cwd=ROOT,env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
extra_stream=(out/'observer.log').open('w')
observer_script=(ROOT/os.environ.get('GRASP_OBSERVER','tools/observe_grasp_stage3.py')).resolve();assert observer_script.is_relative_to(ROOT/'tools') and observer_script.is_file()
observer_python=Path(os.environ.get('GRASP_OBSERVER_PYTHON',sys.executable)).absolute();assert observer_python.is_file()
extra=subprocess.Popen([str(observer_python),str(observer_script)],cwd=ROOT,env=env,stdout=extra_stream,stderr=subprocess.STDOUT,start_new_session=True)
owned[(extra.pid,psutil.Process(extra.pid).create_time())]=psutil.Process(extra.pid)
print('GRASP_TEST_SESSION',out,flush=True)
try:
 last_view='';gui_announced=False
 while time.monotonic()-start<seconds and launcher.poll() is None:
  if gui_requested and not gui_announced and (out/'gui_window.json').exists():print('GAZEBO_GUI_READY: Windows WSLg window visible; '+('stationary startup only, no mission' if os.environ.get('GRASP_NO_MISSION')=='1' else 'physical mission starts shortly'),flush=True);gui_announced=True
  outcome=out/'outcome.json'
  if extra.poll() is not None:
   time.sleep(3)
   if not outcome.exists():write('observer_failure.json',{'returncode':extra.returncode,'wall':time.monotonic()})
   break
  if (out/'process_events.jsonl').exists():
   events=[json.loads(line) for line in (out/'process_events.jsonl').read_text().splitlines() if line.strip()]
   failures=[v for v in events if v['kind']=='exit' and v['returncode'] not in [0,None]]
   if failures:write('crash_stop.json',{'events':failures,'wall':time.monotonic()});break
  state=out/'view_state.json'
  if state.exists():
   try:
    entry=json.loads(state.read_text());view=entry.get('view','')
    if view!=last_view:print(('VIEW_CHANGED: ' if entry.get('accepted') else 'VIEW_REQUEST_FAILED: ')+view,flush=True);last_view=view
   except json.JSONDecodeError:pass
  try:
   for p in psutil.Process(launcher.pid).children(recursive=True):owned[(p.pid,p.create_time())]=p
  except psutil.NoSuchProcess:pass
  if not ready and ((focused and (out/'progress.json').exists()) or ((out/'frames').exists() and list((out/'frames').glob('*.npz')))):
   ready=True;print('FOCUSED_CONTROLLERS_READY' if focused else 'RGBD_READY',out,flush=True)
  now=time.monotonic()
  if now-last_resource>2:
   rss=0
   for process in owned.values():
    try:rss+=process.memory_info().rss
    except psutil.NoSuchProcess:pass
   mem=psutil.virtual_memory();resources.append({'wall':now,'cpu_percent':psutil.cpu_percent(),'host_memory_percent':mem.percent,'available_bytes':mem.available,'task_sum_rss_bytes':rss});last_resource=now
   write('resources.json',resources)
   if mem.percent>90:write('resource_stop.json',resources[-1]);break
  if now-last_gpu>10 and Path('/usr/lib/wsl/lib/nvidia-smi').exists():
   probe=subprocess.run(['/usr/lib/wsl/lib/nvidia-smi','--query-gpu=utilization.gpu,memory.used','--format=csv,noheader'],capture_output=True,text=True,timeout=3);resources[-1]['nvidia_gpu']=probe.stdout.strip();last_gpu=now
  time.sleep(.4)
finally:
 closing=True
 exit_wall=time.monotonic()
 write('driver_budget.json', {'begin_monotonic_s':start,'configured_seconds':seconds,
                              'deadline_monotonic_s':start+seconds,'loop_exit_monotonic_s':exit_wall,
                              'watchdog_reached':exit_wall-start>=seconds,
                              'observer_alive_at_exit':extra.poll() is None})
 # Keep the independent observer running while the same existing supervisor
 # stop service cancels motion. Shutting down the recorder first used to leave
 # an unobserved interval while the managed ROS launch was still running.
 stop_reason=('wall_timeout' if time.monotonic()-start>=seconds else
              'signal' if interrupted_signal is not None else
              'memory_limit' if (out/'resource_stop.json').exists() else None)
 if stop_reason and extra.poll() is None and (out/'initial_request.json').is_file():
  stop_receipt={'reason':stop_reason,'deadline_monotonic_s':start+seconds,
                'stop_requested_monotonic_s':time.monotonic(),'simulator_reset':False,
                'observer_running_at_request':True}
  write('continuous_budget_stop.json',stop_receipt)
  try:
   reply=subprocess.run(['ros2','service','call','/continuous/stop','std_srvs/srv/Trigger','{}'],
                        env=env,capture_output=True,text=True,timeout=8)
   stop_receipt.update(returncode=reply.returncode,stdout=reply.stdout,stderr=reply.stderr)
  except subprocess.TimeoutExpired:
   stop_receipt['service_timeout']=True
  try:extra.wait(timeout=6)
  except subprocess.TimeoutExpired:stop_receipt['observer_stop_timeout']=True
  stop_receipt['observer_result_available']=(out/'continuous_observer_result.json').is_file()
  write('continuous_budget_stop.json',stop_receipt)
 try:
  truth=subprocess.run(['gz','topic','-e','-t','/world/simple_maze/pose/info','-n','1','--json-output'],env=env,capture_output=True,text=True,timeout=4)
  (out/'gazebo_truth.json').write_text(truth.stdout)
 except subprocess.TimeoutExpired:pass
 # Save evidence first, then let ROS launch signal each managed node ONCE.
 shutdown_signals=[];shutdown_escalated=False
 if extra.poll() is None:
  extra.send_signal(signal.SIGINT);shutdown_signals.append({'wall':time.monotonic(),'pid':extra.pid,'signal':'SIGINT','role':'observer'})
  try:extra.wait(timeout=20)
  except subprocess.TimeoutExpired:
   shutdown_escalated=True;extra.terminate();shutdown_signals.append({'wall':time.monotonic(),'pid':extra.pid,'signal':'SIGTERM','role':'observer'})
 if launcher.poll() is None:
  launcher.send_signal(signal.SIGINT);shutdown_signals.append({'wall':time.monotonic(),'pid':launcher.pid,'signal':'SIGINT','role':'launch_once'})
  try:launcher.wait(timeout=35)
  except subprocess.TimeoutExpired:shutdown_escalated=True
 if launcher.poll() is None:
  for process in owned.values():
   try:
    if process.is_running():process.terminate();shutdown_signals.append({'wall':time.monotonic(),'pid':process.pid,'signal':'SIGTERM','role':'owned_timeout'})
   except psutil.NoSuchProcess:pass
  launcher.terminate();shutdown_signals.append({'wall':time.monotonic(),'pid':launcher.pid,'signal':'SIGTERM','role':'launch_timeout'})
  try:launcher.wait(timeout=5)
  except subprocess.TimeoutExpired:launcher.kill();launcher.wait(timeout=3)
 for process in owned.values():
  try:
   if process.is_running() and process.status()!=psutil.STATUS_ZOMBIE:
    shutdown_escalated=True;process.kill();shutdown_signals.append({'wall':time.monotonic(),'pid':process.pid,'signal':'SIGKILL','role':'owned_residual'})
  except psutil.NoSuchProcess:pass
 if extra.poll() is None:extra.kill();extra.wait(timeout=3)
 stream.close();extra_stream.close()
 write('shutdown_signals.json',{'signals':shutdown_signals,'escalated':shutdown_escalated,'incoming_signals_during_cleanup':deferred_shutdown_signals})
 after=inventory();write('external_after.json',after)
 changed=[p for p,v in after.items() if before.get(p)!=v]
 newconsole=[p for p in changed if p not in before and Path(p).name=='server_console.log' and Path(p).parent.parent==GZ/'sim/log']
 permitted=set(map(str,FIXED))|set(newconsole)
 violations=[p for p in changed if p not in permitted]
 for p in changed:
  dest=out/'runtime_log_copies'/Path(p).relative_to(GZ);dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(Path(p).read_bytes())
 alive=[]
 for p in owned.values():
  try:
   if p.is_running() and p.status()!=psutil.STATUS_ZOMBIE:alive.append(p.pid)
  except psutil.NoSuchProcess:pass
 write('result.json',{'shutdown_escalated':shutdown_escalated,'observer_returncode':extra.returncode,'interrupted_signal':interrupted_signal,'wall_seconds_including_cleanup':time.monotonic()-start,'ready':ready,'returncode':launcher.returncode,'changed_external_runtime_files':changed,'permission_scope_violations':violations,'new_console_count':len(newconsole),'remaining_owned_processes':alive,'HOME_unchanged':env['HOME']==os.environ['HOME'],'no_recording_evaluator_truth_not_used_for_control':True})
 write('resources.json',resources)
 previous.append({'session':str(out),'wall_seconds':time.monotonic()-start,'adapter':adapter});atomic_json(campaign/'budget.json',previous)
 print('GRASP_TEST_FINISHED',out,flush=True)

# Continuous evidence is independent of the old per-trial frame-ready flag.
