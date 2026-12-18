#!/usr/bin/env python3
"""Recompute a development/frozen-cohort ledger from retained raw evidence."""
import argparse,json,csv,os
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--report-dir',type=Path,required=True);a=p.parse_args();a.report_dir.mkdir(parents=True,exist_ok=True);rows=[]
def read(p):
 try:return json.loads(p.read_text())
 except (OSError,ValueError):return {}
for out in sorted(a.root.iterdir()):
 if not out.is_dir() or not (out/'session.json').exists():continue
 raw=Path(read(out/'session.json')['session']);events=[]
 if (raw/'continuous_events.jsonl').exists():
  for line in (raw/'continuous_events.jsonl').open():
   try:events.append(json.loads(line))
   except ValueError:pass
 run=read(out/'run.json');result=read(raw/'continuous_observer_result.json');accept=read(out/'physical_acceptance_v2.json') or read(out/'physical_acceptance.json');video=read(out/'video_metadata.json');manifest=read(out/'runtime_manifest.json');failure=next((e.get('reason') for e in reversed(events) if e['event']=='sequence_failed'),None);classes=[e['active_class'] for e in events if e['event']=='subtask_start'];first=events[0].get('sim',0) if events else 0;last=events[-1].get('sim',0) if events else 0
 if result.get('status')=='COMPLETE' and accept and not accept.get('full_continuous_strict_success'):failure='Independent acceptance: '+','.join(k for k,v in accept['checks'].items() if not v)
 infrastructure=read(raw/'infrastructure_exit.json')
 if infrastructure:failure=infrastructure.get('reason',str(infrastructure))
 row={'trial':out.name,'scope':'startup_probe' if run.get('probe') else ('three_item' if run.get('mission_items')==3 else 'development_subset'),'classes':','.join(classes),'source_head':manifest.get('source_head'),'source_diff_sha256':manifest.get('source_diff_sha256'),'status':('INFRASTRUCTURE_INTERRUPTED' if infrastructure else result.get('status','RUNNING' if not run else 'UNKNOWN')),'runtime_sequence_complete':any(e['event']=='sequence_complete' for e in events),'strict_full_success':accept.get('full_continuous_strict_success',False),'failure':failure or result.get('reason',''),'wall_seconds':run.get('wall_seconds'),'sim_span':last-first,'wall_rtf_estimate':(last-first)/run['wall_seconds'] if run.get('wall_seconds') else None,'video_finalized':run.get('recording_finalized',False),'raw_session':str(raw),'output':str(out),'passed_transfers':','.join(c for c,v in accept.get('per_object',{}).items() if v['passed'])};rows.append(row)
f=a.report_dir/'trial_ledger.json';tmp=f.with_suffix('.tmp');tmp.write_text(json.dumps(rows,indent=2));os.replace(tmp,f)
if rows:
 f=a.report_dir/'trial_metrics.csv';tmp=f.with_suffix('.tmp')
 with tmp.open('w') as stream:
  w=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator="\n");w.writeheader();w.writerows(rows)
 os.replace(tmp,f)
print(json.dumps([{'trial':x['trial'],'status':x['status'],'failure':x['failure']} for x in rows],indent=2))
