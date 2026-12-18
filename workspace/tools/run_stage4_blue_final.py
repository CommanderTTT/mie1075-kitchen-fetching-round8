#!/usr/bin/env python3
"""Two fixed final-only trials; count includes two previous startup failures."""
import os,sys,json,time,subprocess
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];os.chdir(R);root=R/'log/stage4/blue_final_20261026';ledger=root/'final_ledger.json';rows=json.load(open(ledger)) if ledger.exists() else [];assert all(r['outcome'].get('active_observation_physical_pass') for r in rows),'Existing failed test: stop'
for group in [610,611]:
 if any(x['group']==group for x in rows):continue
 limit=time.monotonic()+10
 while True:
  active=[p.info for p in psutil.process_iter(['pid','name','status']) if p.info['name'] in ['gz','ruby','move_group','orchestrator_node'] and p.info['status']!=psutil.STATUS_ZOMBIE]
  if not active:break
  if time.monotonic()>limit:raise RuntimeError('Existing simulation; refuse duplicate')
  time.sleep(.25)
 pointer=root/f'test_{group}_session.json';assert not pointer.exists();env=os.environ.copy();env.update(GRASP_SCENE=str(root/f'scene_{group}'),GRASP_LAUNCH_PACKAGE='perception_stage2',GRASP_RECORD_LAUNCH='active_observation.launch.py',GRASP_OBSERVER='tools/observe_stage4_blue_final.py',GRASP_OBSERVER_PYTHON=str(R/'.venv-yolo/bin/python3'),GRASP_ADAPTER='NVIDIA',GRASP_GUI='0',GRASP_NO_MISSION='1',GRASP_SECONDS='420',GRASP_CAMPAIGN='log/grasp_stage3/blue_final_20261026',GRASP_SESSION_POINTER=str(pointer));print('BEGIN',group,flush=True);start=time.monotonic()
 with (root/f'test_{group}_driver.log').open('w') as stream:
  result=subprocess.run([sys.executable,'tools/run_grasp_stage3.py','--allow-runtime-log-exceptions'],env=env,stdout=stream,stderr=subprocess.STDOUT,timeout=500)
 session=Path(json.load(open(pointer))['session']);outcome=json.load(open(session/'outcome.json')) if (session/'outcome.json').exists() else {'active_observation_physical_pass':False,'error':'no outcome'};rows.append({'group':group,'session':str(session),'returncode':result.returncode,'wall_seconds':time.monotonic()-start,'outcome':outcome});temp=ledger.with_suffix('.tmp');temp.write_text(json.dumps(rows,indent=2)+'\n');temp.replace(ledger);print(json.dumps(rows[-1]),flush=True)
 if not outcome.get('active_observation_physical_pass'):raise SystemExit('Final trial failed; no automatic next trial')
