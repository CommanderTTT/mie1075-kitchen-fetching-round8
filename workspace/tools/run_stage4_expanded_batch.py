#!/usr/bin/env python3
"""Serial16-trial formal cohort, five-hour hard window, durable checkpoints."""
import os,json,subprocess,sys,time,datetime,hashlib
from pathlib import Path
import psutil
R=Path(__file__).resolve().parents[1];os.chdir(R);out=R/'docs/verification/stage4/expanded_20261026';ledger=out/'trial_ledger_v2.json';protocol=json.load(open(out/'protocol.json'));window=json.load(open(out/'window.json'));deadline=window['deadline_epoch'];progress=R/'docs/verification/stage4/PROGRESS.md';source_commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
def checkpoint(message):
 rows=json.load(open(ledger)) if ledger.exists() else [];state={'utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'message':message,'source_commit':source_commit,'completed':len([x for x in rows if x['classification']!='running']),'counts':{k:sum(x['classification']==k for x in rows) for k in ['success','failed','incomplete','running']},'remaining_budget_seconds':max(0,deadline-time.time())};tmp=out/'checkpoint.tmp';tmp.write_text(json.dumps(state,indent=2)+'\n');tmp.replace(out/'checkpoint.json');old=progress.read_text();marker='<!-- EXPANDED_CHECKPOINT_END -->';rest=old.split(marker,1)[1] if marker in old else old;progress.write_text('## Expanded formal evaluation live checkpoint\n\n'+json.dumps(state,ensure_ascii=False,indent=2)+'\n\n'+marker+'\n'+rest);print(json.dumps(state),flush=True)
assert not subprocess.check_output(['git','status','--porcelain','--','src','tools','config'],text=True).strip()
for scenario in protocol['order'][:16]:
 rows=json.load(open(ledger)) if ledger.exists() else []
 if any(x['scenario_id']==scenario for x in rows):continue
 if any(x.get('infrastructure_fault') for x in rows):checkpoint('Stopped: infrastructure fault requires review; no further mission');break
 if time.time()+1000>=deadline:checkpoint('Stopped: insufficient bounded-run budget');break
 for _ in range(40):
  active=[p.info for p in psutil.process_iter(['name','status']) if p.info['name'] in ['gz','ruby','move_group','orchestrator_node'] and p.info['status']!=psutil.STATUS_ZOMBIE]
  if not active:break
  time.sleep(.25)
 else:checkpoint('Stopped: existing simulation, never duplicate');break
 checkpoint('Starting '+scenario)
 driver=R/'log/stage4/expanded_20261026'/('batch_v2_'+scenario+'.log');assert not driver.exists()
 cmd=[sys.executable,'-u','tools/run_stage4_expanded_trial.py','config/stage4/expanded_20261026/'+scenario+'.json','--allow-runtime-log-exceptions','--window-start-utc',window['start_utc'],'--window-minutes','285']
 with driver.open('w') as f:child=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,timeout=min(1150,max(1,deadline-time.time())))
 checkpoint('Completed '+scenario+' runner exit '+str(child.returncode))
 if child.returncode:checkpoint('Stopped: runner defect, preserve evidence');break
checkpoint('Batch stopped; no new missions')
