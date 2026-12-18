#!/usr/bin/env python3
"""Detach ONE authorized test from terminal lifetime, with task-local stdout/PID."""
import argparse,datetime,json,os,subprocess,hashlib
from pathlib import Path
import psutil
from stage3_durable_evidence import atomic_json
from stage3_shutdown_assessment import assess_shutdown_only
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--mode',required=True,choices=['startup','mission']);p.add_argument('--accept-known-shutdown-defect',action='store_true');a=p.parse_args();shutdown_assessment=None
assert Path.cwd().resolve()==ROOT
if a.mode=='mission':
    starts=list((ROOT/'log/grasp_stage3/stable_20261024').glob('startup_*'))
    if not starts:raise SystemExit('No startup gate; refusing mission')
    latest=max(starts,key=lambda x:x.stat().st_mtime)
    session=Path(json.loads((latest/'session.json').read_text())['session']);assert session.resolve().is_relative_to(ROOT)
    gate_path=session/'startup_gate.json'
    if not gate_path.exists():raise SystemExit('Startup shutdown not verified; refusing mission')
    gate=json.loads(gate_path.read_text())
    if not gate.get('startup_shutdown_passed'):
        if not a.accept_known_shutdown_defect:raise SystemExit('Startup/shutdown failed; explicit reviewed shutdown-only policy required')
        shutdown_assessment=assess_shutdown_only(session,gate)
        if not shutdown_assessment['eligible_with_explicit_shutdown_defect_acceptance']:raise SystemExit('Evidence does not isolate a known shutdown-only defect; refusing mission')
    if any(not (ROOT/k).exists() or hashlib.sha256((ROOT/k).read_bytes()).hexdigest()!=v for k,v in gate['control_source_sha256'].items()):raise SystemExit('Control source changed since startup test; refusing mission')

for process in psutil.process_iter(['pid','name','cmdline']):
 try:
  cmd=' '.join(process.info['cmdline'] or [])
  if process.info['name'] in ['gz','ruby','move_group','orchestrator_node'] or ('python' in (process.info['name'] or '') and any('tools/'+x in cmd for x in ['run_grasp_stage3.py','observe_grasp_stage3.py'])):raise RuntimeError('Existing simulation/driver PID '+str(process.pid)+'; refusing duplicate')
 except psutil.NoSuchProcess:pass
folder=ROOT/'log/grasp_stage3/stable_20261024'/(a.mode+'_'+datetime.datetime.now().strftime('%H%M%S_%f'));folder.mkdir(parents=True)
atomic_json(folder/'shutdown_policy.json',{'explicit_known_shutdown_defect_accepted':a.accept_known_shutdown_defect,'assessment':shutdown_assessment})
env=os.environ.copy();env.update(GRASP_GUI='1',GRASP_INTEGRATED='1',GRASP_NO_MISSION='1' if a.mode=='startup' else '0',GRASP_TREE='stage3_delivery.xml',GRASP_SCENE=str(ROOT/'log/grasp_stage3/end_to_end_20261024/fixture'),GRASP_SECONDS='110' if a.mode=='startup' else '900',GRASP_SETTLE_SIM_SECONDS='30',GRASP_ADAPTER='NVIDIA',GRASP_SESSION_POINTER=str(folder/'session.json'),PYTHONUNBUFFERED='1')
with (folder/'driver.log').open('w') as stream:process=subprocess.Popen(['python3','-u',str(ROOT/'tools/run_grasp_stage3.py'),'--allow-runtime-log-exceptions'],cwd=ROOT,env=env,stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
atomic_json(folder/'driver.json',{'pid':process.pid,'create_time':psutil.Process(process.pid).create_time(),'mode':a.mode,'new_session':True,'stdin':'DEVNULL','stdout':str(folder/'driver.log')});print(folder)
