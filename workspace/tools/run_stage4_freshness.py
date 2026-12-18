#!/usr/bin/env python3
"""One bounded state freshness test, no navigation or manipulation requests."""
import os,sys,subprocess,datetime,json,argparse,psutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];os.chdir(ROOT)
p=argparse.ArgumentParser();p.add_argument('--profile',choices=['original','fast'],required=True);p.add_argument('--allow-runtime-log-exceptions',action='store_true');a=p.parse_args();assert a.allow_runtime_log_exceptions
for proc in psutil.process_iter(['name']):
 if proc.info['name'] in ['gz','move_group','docking_node','orchestrator_node']:raise SystemExit('Existing ROS/Gazebo process; refusing duplicate test')
run=ROOT/'log/stage4/freshness_20261026'/datetime.datetime.now(datetime.timezone.utc).strftime('%H%M%S_%f');run.mkdir(parents=True)
subprocess.run([sys.executable,'tools/prepare_stage4_performance.py','--output',str(run/'fixture'),'--profile',a.profile,'--rtf','1'],check=True)
env=os.environ.copy();env.update(STAGE4_STATE_TRACE='1',GRASP_CAMPAIGN='log/grasp_stage3/freshness_20261026',GRASP_SCENE=str(run/'fixture'),GRASP_SECONDS='125',GRASP_INTEGRATED='1',GRASP_NO_MISSION='1',GRASP_GUI='0',GRASP_HEADLESS='1',GRASP_RECORD_LAUNCH='stage4_fast_recorded.launch.py' if a.profile=='fast' else 'stage4_recorded.launch.py',GRASP_OBSERVER='tools/probe_stage4_freshness.py',GRASP_ADAPTER='NVIDIA',GRASP_SESSION_POINTER=str(run/'session.json'),GRASP_DDS_TRANSPORT='UDPv4',PYTHONUNBUFFERED='1')
print(run,flush=True)
with (run/'driver.log').open('w') as f:
 child=subprocess.Popen([sys.executable,'tools/run_grasp_stage3.py','--allow-runtime-log-exceptions'],env=env,stdout=f,stderr=subprocess.STDOUT)
 try:child.wait(timeout=230)
 except (subprocess.TimeoutExpired,KeyboardInterrupt):
  child.terminate();child.wait(timeout=80)
print((run/'driver.log').read_text(),flush=True)
