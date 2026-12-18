#!/usr/bin/env python3
"""Exactly two predeclared perception-only heldout trials; stop on any failure."""
import os,json,subprocess,sys,time
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];os.chdir(R);root=R/'log/stage4/active_vision_20261026';ledger=root/'final_trial_ledger.json';rows=json.load(open(ledger)) if ledger.exists() else [];assert all(r['outcome']['active_observation_physical_pass'] for r in rows),'Existing failed trial: inspect, do not repeat'
for group in [510,511]:
 if any(r['group']==group for r in rows):continue
 until=time.monotonic()+10
 while True:
  active=[p.info for p in psutil.process_iter(['pid','name','status']) if p.info['name'] in ['gz','ruby','move_group','orchestrator_node'] and p.info['status']!=psutil.STATUS_ZOMBIE]
  if not active:break
  if time.monotonic()>until:raise RuntimeError('Existing simulation; no duplicate launch '+str(active))
  time.sleep(.25)
 pointer=root/f'test_{group}_session.json';assert not pointer.exists();env=os.environ.copy();env.update(GRASP_SCENE=str(root/f'scene_{group}'),GRASP_LAUNCH_PACKAGE='perception_stage2',GRASP_RECORD_LAUNCH='active_observation.launch.py',GRASP_OBSERVER='tools/observe_stage4_active.py',GRASP_ADAPTER='NVIDIA',GRASP_GUI='0',GRASP_NO_MISSION='1',GRASP_SECONDS='420',GRASP_CAMPAIGN='log/grasp_stage3/active_vision_20261026',GRASP_SESSION_POINTER=str(pointer));start=time.monotonic();print('BEGIN',group,flush=True)
 with (root/f'test_{group}_driver.log').open('w') as f:
  proc=subprocess.run([sys.executable,'tools/run_grasp_stage3.py','--allow-runtime-log-exceptions'],env=env,stdout=f,stderr=subprocess.STDOUT,timeout=500)
 s=Path(json.load(open(pointer))['session']);outcome=json.load(open(s/'outcome.json')) if (s/'outcome.json').exists() else {'active_observation_physical_pass':False,'error':'no outcome'};rows.append({'group':group,'session':str(s),'driver_returncode':proc.returncode,'wall_seconds':time.monotonic()-start,'outcome':outcome});tmp=ledger.with_suffix('.tmp');tmp.write_text(json.dumps(rows,indent=2)+'\n');tmp.replace(ledger);print(json.dumps(rows[-1]),flush=True)
 if not outcome['active_observation_physical_pass']:raise SystemExit('Preserve failure; no next trial')
