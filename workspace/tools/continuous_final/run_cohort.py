#!/usr/bin/env python3
"""Execute the frozen balanced plan, stopping for diagnosis on the first failure.
Resumption skips only finalized complete trial records, never mid-mission state.
"""
import argparse,json,subprocess,sys,time,os
from pathlib import Path
R=Path(__file__).resolve().parents[2];p=argparse.ArgumentParser();p.add_argument('--frozen',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--only');p.add_argument('--gui-first',action='store_true');p.add_argument('--include-optional',action='store_true');a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R/'log');out.mkdir(parents=True,exist_ok=True);manifest=json.loads(a.frozen.read_text());ledger=out/'cohort_ledger.jsonl'
def write(row):
 with ledger.open('a') as f:f.write(json.dumps(dict(wall_unix=time.time(),**row))+'\n');f.flush();os.fsync(f.fileno())
for i,cell in enumerate(manifest['cohort_order']+(manifest.get('optional_cohort_order',[]) if a.include_optional else [])):
 if a.only and cell['id']!=a.only:continue
 trial=out/cell['id'];report=trial/'physical_acceptance_final_v1.json'
 if trial.exists():
  assert report.exists() and (trial/'run.json').exists(),'Existing incomplete trial requires inspection, never automatic repeat/resume'
  assert json.loads((trial/'runtime_manifest.json').read_text())['frozen_candidate_manifest']==str(a.frozen.resolve()),'Another frozen cohort occupies trial ID'
  if not json.loads(report.read_text())['full_continuous_strict_success']:raise SystemExit('Finalized failed trial retained; diagnose before any continuation')
  write(dict(event='existing_finalized_pass_preserved',**cell));continue
 write(dict(event='attempt_started',**cell));args=['bash',str(R/'tools/continuous_final/demo.bash'),'start','--layout',cell['layout'],'--output',str(trial),'--frozen',str(a.frozen.resolve()),'--seconds','2400']
 if a.gui_first and i==0:args.append('--gui')
 with (out/(cell['id']+'_console.log')).open('w') as stream:code=subprocess.call(args,cwd=R,stdout=stream,stderr=subprocess.STDOUT)
 result=json.loads(report.read_text()) if report.exists() else {};row=dict(event='attempt_finalized',exit_code=code,physical_success=result.get('full_continuous_strict_success',False),evidence_complete=report.exists(),report=str(report),**cell);write(row);print(json.dumps(row),flush=True)
 if code or not row['physical_success']:raise SystemExit('Stopped cohort for diagnosis; no failed attempt discarded or automatic retry')
