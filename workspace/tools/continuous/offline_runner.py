#!/usr/bin/env python3
"""Bounded diagnostic ROS stack, no Gazebo or execution clients."""
from pathlib import Path
import os,subprocess,signal,time,psutil,datetime,json
ROOT=Path(__file__).resolve().parents[2];os.chdir(ROOT);out=ROOT/'log/grasp_stage3'/('place_probe_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir()
env=os.environ.copy();env.update(ROS_DOMAIN_ID=os.environ.get('COUNTER_DOMAIN','227'),FASTDDS_BUILTIN_TRANSPORTS='UDPv4',ROS_LOG_DIR=str(out/'ros'),ROS_HOME=str(out/'ros_home'),PLACE_PROBE_OUTPUT=str(out),PYTHONDONTWRITEBYTECODE='1')
for key,sub in [('TMPDIR','tmp'),('XDG_CACHE_HOME','cache')]:
 folder=out/sub;folder.mkdir();env[key]=str(folder)
probe_script=(ROOT/os.environ.get('PLACE_PROBE_SCRIPT','tools/probe_stage3_place.py')).resolve();assert probe_script.is_relative_to(ROOT/'tools') and probe_script.is_file()
seconds=int(os.environ.get('PLACE_PROBE_SECONDS','80'));assert 10<=seconds<=180
(out/'inputs.json').write_text(json.dumps({key:os.environ[key] for key in ['PLACE_REPLAY_SESSION','PLACE_PROBE_SCRIPT','PLACE_PROBE_CPP','PLACE_CPP_TREE','PLACE_PROBE_DEPTH','PLACE_PROBE_HEIGHT','PLACE_PROBE_JAWS','PLACE_PROBE_BASE','PLACE_PROBE_INITIAL','PLACE_LINEAR_CARTESIAN','PLACE_LINEAR_JOINT_TARGET','PLACE_PROBE_SECONDS'] if key in os.environ},indent=2)+'\n')
stream=(out/'startup.log').open('w');p=subprocess.Popen(['ros2','launch','mobile_manipulator_moveit_config','move_group.launch.py','use_sim_time:=false','ros2_control_hardware_type:=mock'],env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True);owned={};start=time.monotonic();probe=None
try:
 probe=subprocess.Popen(['python3',str(probe_script)],env=env,stdout=(out/'probe.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True);owned[probe.pid]=psutil.Process(probe.pid)
 while time.monotonic()-start<seconds and probe.poll() is None:
  for parent in [p,probe]:
   try:
    for child in psutil.Process(parent.pid).children(recursive=True):owned[child.pid]=child
   except psutil.NoSuchProcess:pass
  time.sleep(.2)
finally:
 for child in owned.values():
  try:child.send_signal(signal.SIGINT)
  except psutil.NoSuchProcess:pass
 try:os.killpg(p.pid,signal.SIGINT)
 except ProcessLookupError:pass
 try:p.wait(timeout=5)
 except subprocess.TimeoutExpired:
  for child in owned.values():
   try:child.kill()
   except psutil.NoSuchProcess:pass
  try:os.killpg(p.pid,signal.SIGKILL)
  except ProcessLookupError:pass
  p.wait(timeout=2)
 if probe.poll() is None:probe.kill()
 probe.wait(timeout=2);stream.close()
 (out/'run.json').write_text(json.dumps({'wall_seconds':time.monotonic()-start,'probe_returncode':probe.returncode,'no_execution':True},indent=2));print(out)
