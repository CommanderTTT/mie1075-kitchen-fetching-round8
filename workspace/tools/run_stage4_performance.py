#!/usr/bin/env python3
"""One short profiling or focused regression run; fresh server, never batch loops."""
import argparse,os,json,datetime,subprocess,sys,psutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];os.chdir(ROOT)
p=argparse.ArgumentParser();p.add_argument('--profile',choices=['original','cameras_off','fast'],required=True);p.add_argument('--rtf',type=float,choices=[1.,1.5,2.],default=1.);p.add_argument('--transport',choices=['UDPv4','DEFAULT'],default='UDPv4');p.add_argument('--release',action='store_true');p.add_argument('--reset-probe',action='store_true');p.add_argument('--mission',action='store_true');p.add_argument('--allow-experimental-motion',action='store_true');p.add_argument('--allow-runtime-log-exceptions',action='store_true');a=p.parse_args();assert a.allow_runtime_log_exceptions and sum([a.release,a.reset_probe,a.mission])<=1
if (a.profile!='original' or a.rtf!=1.) and (a.mission or a.release) and not a.allow_experimental_motion:raise SystemExit('Fast mode failed physical freshness precheck; motion is not formally qualified. New explicitly authorized debugging requires --allow-experimental-motion; safety checks stay enabled.')
for proc in psutil.process_iter(['pid','name']):
 if proc.info['name'] in ['gz','ruby','move_group','orchestrator_node']:raise RuntimeError('Existing simulation '+str(proc.info))
run=ROOT/'log/stage4/performance'/datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');run.mkdir();scene=run/'fixture'
cmd=[sys.executable,str(ROOT/'tools/prepare_stage4_performance.py'),'--output',str(scene),'--profile',a.profile,'--rtf',str(a.rtf)]+(['--release'] if a.release else []);subprocess.run(cmd,check=True)
env=os.environ.copy();env.update(GRASP_CAMPAIGN='log/grasp_stage3/performance_20261026',GRASP_SCENE=str(scene),GRASP_SECONDS='900' if a.mission else ('450' if a.release else '110'),PERF_SECONDS='85',GRASP_SENSOR_COUNTER='1' if a.release or a.mission else '0',GRASP_DDS_TRANSPORT=a.transport,GRASP_INTEGRATED='0' if a.release else '1',GRASP_FOCUSED_RELEASE='1' if a.release else '0',GRASP_NO_MISSION='0' if a.release or a.mission else '1',GRASP_GUI='0',GRASP_HEADLESS='1',GRASP_TREE='stage3_alignment_release.xml' if a.release else 'stage3_alignment_full.xml',GRASP_RECORD_LAUNCH='stage4_fast_recorded.launch.py' if a.profile=='fast' else 'stage4_recorded.launch.py',GRASP_OBSERVER='tools/probe_stage4_reset.py' if a.reset_probe else ('tools/observe_grasp_stage3.py' if a.release or a.mission else 'tools/profile_stage4_observer.py'),GRASP_ADAPTER='NVIDIA',GRASP_SETTLE_SIM_SECONDS='25',GRASP_SESSION_POINTER=str(run/'session.json'),PYTHONUNBUFFERED='1')
(run/'config.json').write_text(json.dumps({'profile':a.profile,'target_rtf':a.rtf,'dds_transport':a.transport,'focused_release':a.release,'reset_probe':a.reset_probe,'full_mission':a.mission,'source_head':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()},indent=2)+'\n');print('PERFORMANCE_RUN',run,flush=True)
with (run/'driver.log').open('w') as f:
 r=subprocess.Popen([sys.executable,str(ROOT/'tools/run_grasp_stage3.py'),'--allow-runtime-log-exceptions'],env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
 sampler=None
 if a.mission or a.release:sampler=subprocess.Popen([sys.executable,str(ROOT/'tools/profile_stage4_processes.py'),'--pid',str(r.pid),'--start-ticks',Path(f'/proc/{r.pid}/stat').read_text().rsplit(')',1)[1].split()[19],'--output',str(run/'process_profile.json')])
 try:r.wait(timeout=1000 if a.mission else (550 if a.release else 190))
 except subprocess.TimeoutExpired:r.terminate();r.wait(timeout=75)
 finally:
  if sampler is not None and sampler.poll() is None:sampler.terminate();sampler.wait(timeout=6)
print('FINISHED',r.returncode,run,flush=True)
