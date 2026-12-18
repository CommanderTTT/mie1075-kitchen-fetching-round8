#!/usr/bin/env python3
"""Bounded static-camera collection cohort, counted in the shared physical ledger."""
import argparse,json,time,subprocess,sys,datetime
from pathlib import Path
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_quintic_20261027';p=argparse.ArgumentParser();p.add_argument('--groups',type=int,nargs='+',required=True);p.add_argument('--attempt',type=int,default=1);p.add_argument('--config',type=Path,default=R/'config/kitchen_objects_dataset_v2.json');a=p.parse_args();window=json.load(open(D/'window.json'));config=json.load(open(a.config));root=R/'log/kitchen_objects_quintic_20261027/data_collection'
for group in a.groups:
 rows=json.load(open(D/'trials.json'));assert time.time()+150<window['deadline_epoch'];assert sum(r['kind'] not in ['baseline','mission'] for r in rows)<16;ident='D'+str(group)+('_r'+str(a.attempt) if a.attempt>1 else '');assert not any(r['id']==ident for r in rows);scene=next(v for v in config['scenes'] if v['group']==group);entry={'id':ident,'kind':'data','group':group,'split':scene['split'],'fixture':str(R/scene['scene']),'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'status':'running','utc':datetime.datetime.now(datetime.timezone.utc).isoformat()};rows.append(entry)
 def save():tmp=D/'trials.tmp';tmp.write_text(json.dumps(rows,indent=2)+'\n');tmp.replace(D/'trials.json')
 save();start=time.monotonic();cmd=[sys.executable,str(R/'tools/run_stage4_taskview_collection.py'),'--config',str(a.config),'--root',str(root),'--groups',str(group),'--allow-runtime-log-exceptions'];ret=subprocess.run(cmd,timeout=160);ledger=json.load(open(root/'collection_ledger.json')) if (root/'collection_ledger.json').exists() else [];result=next((v for v in reversed(ledger) if v['group']==group),None);entry.update(status='finished',returncode=ret.returncode,wall_seconds=time.monotonic()-start,collection=result)
 if result:entry['session']=result['session']
 save()
 if not result or not result['success']:raise SystemExit('Collection failure preserved; diagnose before another group')
