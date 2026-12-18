#!/usr/bin/env python3
"""Inspect (default) or stop ONLY one recorded trial's unique owned processes."""
import argparse,json,signal,time
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--stop',action='store_true',help='Explicitly request bounded graceful stop; default is read-only');a=p.parse_args();folder=a.output.resolve();assert folder.is_relative_to(R/'log');pointer=folder/'session.json';assert pointer.exists(),'No recorded session pointer';session=Path(json.load(open(pointer))['session']).resolve();assert session.is_relative_to(R/'log/grasp_stage3/runtime') and (session/'environment.json').exists();driver=[];children=[]
for proc in psutil.process_iter(['pid','name','status','cmdline']):
 try:
  if proc.info['status']=='zombie':continue
  env=proc.environ();cmd=' '.join(proc.info['cmdline'] or [])
  if 'run_grasp_stage3.py' in cmd and env.get('GRASP_SESSION_POINTER')==str(pointer) and Path(proc.cwd()).resolve()==R:driver.append(proc)
  elif env.get('ROS_LOG_DIR')==str(session/'ros'):children.append(proc)
 except(psutil.NoSuchProcess,psutil.AccessDenied):pass
assert len(driver)<=1,'Ambiguous driver ownership; refusing signals'
record={'output':str(folder),'session':str(session),'driver_pids':[p.pid for p in driver],'unique_ROS_LOG_DIR_child_pids':[p.pid for p in children],'mode':'stop' if a.stop else 'read_only','signals':[]}
if a.stop:
 for proc in driver:
  try:proc.send_signal(signal.SIGTERM);record['signals'].append({'wall':time.monotonic(),'pid':proc.pid,'signal':'SIGTERM','role':'driver_with_graceful_handler'});proc.wait(timeout=90)
  except psutil.NoSuchProcess:pass
  except psutil.TimeoutExpired:record['driver_timeout']=True
 # Recheck ownership immediately before any residual signal; never match by name/domain.
 owned=[]
 for proc in psutil.process_iter(['status']):
  try:
   if proc.is_running() and proc.status()!='zombie' and proc.environ().get('ROS_LOG_DIR')==str(session/'ros'):owned.append(proc)
  except(psutil.NoSuchProcess,psutil.AccessDenied):pass
 for sig,timeout in [(signal.SIGINT,4),(signal.SIGTERM,4),(signal.SIGKILL,3)]:
  for proc in owned:
   try:proc.send_signal(sig);record['signals'].append({'wall':time.monotonic(),'pid':proc.pid,'signal':sig.name,'role':'unique_session_residual'})
   except psutil.NoSuchProcess:pass
  _,owned=psutil.wait_procs(owned,timeout=timeout)
 record['remaining_owned_pids']=[p.pid for p in owned];record['remaining_driver_pids']=[]
 for proc in driver:
  try:
   if proc.is_running() and proc.status()!='zombie':record['remaining_driver_pids'].append(proc.pid)
  except psutil.NoSuchProcess:pass
 dest=folder/('operator_stop_'+str(time.time_ns())+'.json');dest.write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record,indent=2))
