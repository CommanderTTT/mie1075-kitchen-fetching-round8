#!/usr/bin/env python3
"""Bounded perception-only scene collection; one server at a time, no mission actions."""
import argparse,os,json,subprocess,sys,datetime
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];os.chdir(R);p=argparse.ArgumentParser();p.add_argument('--config',type=Path,default=R/'config/stage4/taskview_collection_20261026.json');p.add_argument('--root',type=Path,default=R/'log/stage4/taskview_yolo_20261026');p.add_argument('--groups',nargs='+',type=int,required=True);p.add_argument('--allow-runtime-log-exceptions',action='store_true');a=p.parse_args();assert a.allow_runtime_log_exceptions
assert a.root.resolve().is_relative_to(R) and a.config.resolve().is_relative_to(R);a.root.mkdir(parents=True,exist_ok=True);cfg=json.loads(a.config.read_text());ledger=a.root/'collection_ledger.json';rows=json.loads(ledger.read_text()) if ledger.exists() else []
for group in a.groups:
 for proc in psutil.process_iter(['name']):
  if proc.info['name'] in ['gz','ruby','move_group','orchestrator_node']:raise SystemExit('Existing simulation: refuse duplicate')
 assert not any(x['group']==group and x.get('success') for x in rows),'Group already collected'
 c=next(x for x in cfg['scenes'] if x['group']==group);run=a.root/('capture_'+str(group)+'_'+datetime.datetime.now().strftime('%H%M%S'));run.mkdir();env=os.environ.copy();env.update(PERCEPTION_SCENE=str(R/c['scene']),PERCEPTION_LAUNCH='taskview_collection.launch.py',PERCEPTION_ADAPTER='NVIDIA',PERCEPTION_METHOD='baseline',PERCEPTION_OBSERVER='tools/collect_stage4_taskview.py',PERCEPTION_SESSION_POINTER=str(run/'session.json'),PERCEPTION_SECONDS='65',PYTHONUNBUFFERED='1');print('CAPTURE',group,flush=True)
 with (run/'driver.log').open('w') as f:
  child=subprocess.Popen([sys.executable,'tools/run_perception_test.py','--allow-runtime-log-exceptions'],env=env,stdout=f,stderr=subprocess.STDOUT)
  try:child.wait(timeout=110)
  except (KeyboardInterrupt,subprocess.TimeoutExpired):child.terminate();child.wait(timeout=20);raise
 s=Path(json.loads((run/'session.json').read_text())['session']);done=json.loads((s/'collection_done.json').read_text()) if (s/'collection_done.json').exists() else {'success':False,'error':'capture did not finish'};row={'group':group,'split':c['split'],'run':str(run),'session':str(s),'returncode':child.returncode,**done};rows.append(row);tmp=ledger.with_suffix('.tmp');tmp.write_text(json.dumps(rows,indent=2)+'\n');tmp.replace(ledger);print(json.dumps(row),flush=True)
 if not row['success']:raise SystemExit('Collection failed, preserve evidence and diagnose before continuing')
