#!/usr/bin/env python3
"""Bounded per-task ledger + terminal-independent Stage3 experiment driver."""
import argparse,json,os,subprocess,datetime,hashlib
from pathlib import Path
import psutil
from stage3_durable_evidence import atomic_json
ROOT=Path(__file__).resolve().parents[1];base=ROOT/'log/grasp_stage3/alignment_20261024';base.mkdir(exist_ok=True)
p=argparse.ArgumentParser();p.add_argument('--kind',choices=['pick','transport','release','mission'],required=True);p.add_argument('--fixture',type=Path,required=True);p.add_argument('--seconds',type=int,default=240);p.add_argument('--headless',action='store_true');a=p.parse_args();fixture=a.fixture.resolve();assert fixture.is_relative_to(ROOT) and 60<=a.seconds<=900
ledger=base/'trials.json';trials=json.loads(ledger.read_text()) if ledger.exists() else []
def physical_attempt(t):
 # Preserve every launch; exclude only a proven pre-goal startup failure.
 pointer=Path(t['folder'])/'session.json'
 if pointer.exists():
  session=Path(json.loads(pointer.read_text())['session']);outcome=session/'outcome.json';result=session/'result.json'
  if outcome.exists() and result.exists():
   o=json.loads(outcome.read_text());r=json.loads(result.read_text())
   if o.get('goal_sent') is False and r.get('ready') is False:return False
 return True
assert sum(t['kind']=='mission' and physical_attempt(t) for t in trials)<3 if a.kind=='mission' else sum(t['kind']!='mission' and physical_attempt(t) for t in trials)<12
for process in psutil.process_iter(['pid','name','cmdline']):
 try:
  cmd=' '.join(process.info['cmdline'] or [])
  if process.info['name'] in ['gz','ruby','move_group','orchestrator_node'] or ('python' in (process.info['name'] or '') and any('tools/'+x in cmd for x in ['run_grasp_stage3.py','observe_grasp_stage3.py'])):raise RuntimeError('Existing task/simulation '+str(process.pid))
 except psutil.NoSuchProcess:pass
folder=base/(a.kind+'_'+datetime.datetime.now().strftime('%H%M%S_%f'));folder.mkdir();tree={'pick':'stage3_alignment_pick.xml','release':'stage3_alignment_release.xml','transport':'stage3_alignment_transport.xml','mission':'stage3_alignment_full.xml'}[a.kind]
env=os.environ.copy();env.update(GRASP_CAMPAIGN='log/grasp_stage3/alignment_20261024',GRASP_GUI='0' if a.headless else '1',GRASP_HEADLESS='1' if a.headless else '0',GRASP_FOCUSED_RELEASE='1' if a.kind=='release' else '0',GRASP_INTEGRATED='1' if a.kind in ['mission','transport'] else '0',GRASP_TRANSIT_TEST='1' if a.kind=='transport' else '0',GRASP_NO_MISSION='0',GRASP_TREE=tree,GRASP_SCENE=str(fixture),GRASP_SECONDS=str(a.seconds),GRASP_SETTLE_SIM_SECONDS='25' if a.kind!='pick' else '5',GRASP_ADAPTER='NVIDIA',GRASP_SESSION_POINTER=str(folder/'session.json'),PYTHONUNBUFFERED='1')
with (folder/'driver.log').open('w') as f:process=subprocess.Popen(['python3','-u',str(ROOT/'tools/run_grasp_stage3.py'),'--allow-runtime-log-exceptions'],cwd=ROOT,env=env,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
item={'kind':a.kind,'tree':tree,'fixture':str(fixture),'pid':process.pid,'create_time':psutil.Process(process.pid).create_time(),'folder':str(folder),'seconds':a.seconds,'gui':not a.headless,'test_head':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'BT_sha256':hashlib.sha256((ROOT/'src/pick_place_orchestrator/behavior_trees'/tree).read_bytes()).hexdigest()};trials.append(item);atomic_json(ledger,trials);atomic_json(folder/'trial.json',item);print(folder)
