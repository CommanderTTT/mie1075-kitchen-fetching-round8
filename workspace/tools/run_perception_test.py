"""One 100 s viewing session. HOME unchanged; only named runtime-log exceptions.
Optional read-only scene verification and GUI camera pose changes; no robot goals, capture, recording, build or Git operation.
"""
from pathlib import Path
import os,sys,json,datetime,time,subprocess,signal,uuid,random,hashlib,shutil
import psutil
ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/'log/perception_stage2/runtime'
BASE.mkdir(parents=True,exist_ok=True)
GZ=Path.home()/'.gz'
FIXED=[GZ/'auto_default.log',GZ/'rendering/ogre2.log']
if '--allow-runtime-log-exceptions' not in sys.argv:
 raise SystemExit('Permission required only for '+', '.join(map(str,FIXED))+' and one new '+str(GZ/'sim/log/<session-timestamp>/server_console.log')+'; no launch performed.')
adapter=os.environ.get('PERCEPTION_ADAPTER','AMD');assert adapter in ['AMD','NVIDIA']
seconds=int(os.environ.get('PERCEPTION_SECONDS','65'));assert 20<=seconds<=100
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
def write(name,data):(out/name).write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n')
before=inventory();write('external_before.json',before)
if os.environ.get('PERCEPTION_SESSION_POINTER'):
 pointer=Path(os.environ['PERCEPTION_SESSION_POINTER']).resolve();assert pointer.is_relative_to(ROOT);pointer.write_text(json.dumps({'session':str(out)})+'\n')
for p in FIXED:
 q=out/'previous_logs'/p.relative_to(GZ);q.parent.mkdir(parents=True,exist_ok=True);q.write_bytes(p.read_bytes())
env=os.environ.copy()
for key,sub in [('ROS_LOG_DIR','ros'),('ROS_HOME','ros_home'),('GZ_LOG_PATH','common_logs'),('XDG_CACHE_HOME','cache'),('XDG_CONFIG_HOME','config'),('TMPDIR','tmp'),('XDG_RUNTIME_DIR','runtime')]:
 p=out/sub;p.mkdir(mode=0o700);assert p.resolve().is_relative_to(ROOT);env[key]=str(p)
# Explicit supported server-config path: reuse existing settings, copy into dev.
server=out/'server.config';server.write_bytes((GZ/'sim/8/server.config').read_bytes())
env.update(GZ_SIM_SERVER_CONFIG_PATH=str(server),ROS_DOMAIN_ID=str(random.randint(140,199)),GZ_PARTITION='kitchen_view_'+uuid.uuid4().hex,FASTDDS_BUILTIN_TRANSPORTS='UDPv4',GALLIUM_DRIVER='d3d12',MESA_D3D12_DEFAULT_ADAPTER_NAME=adapter,QT_QPA_PLATFORM='xcb',PYTHONDONTWRITEBYTECODE='1')
assert env['HOME']==original_home
write('environment.json',{k:env[k] for k in ['HOME','ROS_LOG_DIR','ROS_HOME','GZ_LOG_PATH','GZ_SIM_SERVER_CONFIG_PATH','XDG_CACHE_HOME','XDG_CONFIG_HOME','XDG_RUNTIME_DIR','TMPDIR','ROS_DOMAIN_ID','GZ_PARTITION','GALLIUM_DRIVER','MESA_D3D12_DEFAULT_ADAPTER_NAME','QT_QPA_PLATFORM']})
# Only renderer preflight, no repeated sensor/map/collision verification.
with (out/'renderer.log').open('w') as f:
 probe=subprocess.run(['python3',str(ROOT/'tools/probe_renderer.py')],env=env,stdout=f,stderr=subprocess.STDOUT,timeout=12)
assert probe.returncode==0 and ('D3D12 ('+adapter) in (out/'renderer.log').read_text(),'AMD renderer unavailable; refusing viewing launch'
code="import rclpy,time; rclpy.init(); n=rclpy.create_node('view_domain_probe'); t=time.monotonic(); exec('while time.monotonic()-t<2: rclpy.spin_once(n,timeout_sec=.1)'); others=[s for s in n.get_node_names() if s!='view_domain_probe']; print(others); n.destroy_node(); rclpy.shutdown(); raise SystemExit(bool(others))"
with (out/'domain.log').open('w') as f:probe=subprocess.run(['python3','-c',code],env=env,stdout=f,stderr=subprocess.STDOUT,timeout=8)
assert probe.returncode==0,'Domain occupied; no launch'
stream=(out/'startup.log').open('w');owned={};start=time.monotonic();ready=False
scene=Path(os.environ['PERCEPTION_SCENE']).resolve();assert scene.is_relative_to(ROOT)
shutil.copy2(scene/'manifest.json',out/'manifest.json')
env['PERCEPTION_EVIDENCE']=str(out)
env['YOLO_CONFIG_DIR']=str(out/'yolo_config')
launcher=subprocess.Popen(['ros2','launch','perception_stage2',os.environ.get('PERCEPTION_LAUNCH','perception_test.launch.py'),'scene_dir:='+str(scene),'capture_dir:='+str(out/'frames'),'method:='+os.environ.get('PERCEPTION_METHOD','baseline'),*(['weights:='+os.environ['PERCEPTION_WEIGHTS']] if os.environ.get('PERCEPTION_WEIGHTS') else []),*(['python_prefix:='+os.environ['PERCEPTION_PYTHON']] if os.environ.get('PERCEPTION_PYTHON') else [])],cwd=ROOT,env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
extra_stream=(out/'observer.log').open('w')
observer_script=(ROOT/os.environ.get('PERCEPTION_OBSERVER','tools/observe_perception.py')).resolve();assert observer_script.is_relative_to(ROOT/'tools') and observer_script.is_file()
extra=subprocess.Popen(['python3',str(observer_script)],cwd=ROOT,env=env,stdout=extra_stream,stderr=subprocess.STDOUT,start_new_session=True)
owned[(extra.pid,psutil.Process(extra.pid).create_time())]=psutil.Process(extra.pid)
print('VIEWING_SESSION',out,flush=True)
def stop_requested(number,frame):raise KeyboardInterrupt
signal.signal(signal.SIGTERM,stop_requested)
try:
 last_view=''
 while time.monotonic()-start<seconds and launcher.poll() is None:
  if os.environ.get('PERCEPTION_OBSERVER')=='tools/collect_stage4_taskview.py' and (out/'collection_done.json').exists():break
  state=out/'view_state.json'
  if state.exists():
   try:
    entry=json.loads(state.read_text());view=entry.get('view','')
    if view!=last_view:print(('VIEW_CHANGED: ' if entry.get('accepted') else 'VIEW_REQUEST_FAILED: ')+view,flush=True);last_view=view
   except json.JSONDecodeError:pass
  try:
   for p in psutil.Process(launcher.pid).children(recursive=True):owned[(p.pid,p.create_time())]=p
  except psutil.NoSuchProcess:pass
  if not ready and (out/'frames').exists() and list((out/'frames').glob('*.npz')):
   ready=True;print('RGBD_READY',out,flush=True)
  time.sleep(.4)
finally:
 try:
  truth=subprocess.run(['gz','topic','-e','-t','/world/simple_maze/pose/info','-n','1','--json-output'],env=env,capture_output=True,text=True,timeout=4)
  (out/'gazebo_truth.json').write_text(truth.stdout)
 except subprocess.TimeoutExpired:pass
 # Signals restricted to identity-checked descendants and this launch group.
 for p in owned.values():
  try:p.send_signal(signal.SIGINT)
  except psutil.NoSuchProcess:pass
 try:os.killpg(launcher.pid,signal.SIGINT)
 except ProcessLookupError:pass
 deadline=time.monotonic()+8
 while time.monotonic()<deadline and launcher.poll() is None:time.sleep(.1)
 for p in owned.values():
  try:p.terminate()
  except psutil.NoSuchProcess:pass
 time.sleep(1)
 for p in owned.values():
  try:p.kill()
  except psutil.NoSuchProcess:pass
 try:os.killpg(launcher.pid,signal.SIGKILL)
 except ProcessLookupError:pass
 launcher.wait(timeout=2);stream.close()
 if extra is not None:
  extra.wait(timeout=2);extra_stream.close()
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
 write('result.json',{'wall_seconds_including_cleanup':time.monotonic()-start,'ready':ready,'returncode':launcher.returncode,'changed_external_runtime_files':changed,'permission_scope_violations':violations,'new_console_count':len(newconsole),'remaining_owned_processes':alive,'HOME_unchanged':env['HOME']==os.environ['HOME'],'no_recording_no_commands':os.environ.get('PERCEPTION_OBSERVER')!='tools/collect_stage4_taskview.py','no_nav_arm_gripper_commands':True,'static_fixture_pose_preparation':os.environ.get('PERCEPTION_OBSERVER')=='tools/collect_stage4_taskview.py'})
 print('VIEWING_FINISHED',out,flush=True)

if not ready:raise SystemExit('Perception startup/capture failed; inspect session evidence')
