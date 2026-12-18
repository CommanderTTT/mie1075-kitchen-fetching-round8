#!/usr/bin/env python3
"""One-command full demo; status/stop address one explicitly owned output only."""
import argparse,json,os,subprocess,sys,time
from pathlib import Path
R=Path(__file__).resolve().parents[2]
p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True)
a=sub.add_parser('start');a.add_argument('--layout',choices=['A','B'],default='A');a.add_argument('--gui',action='store_true');a.add_argument('--no-record',action='store_true');a.add_argument('--output',type=Path,required=True);a.add_argument('--frozen',type=Path);a.add_argument('--seconds',type=int,default=2400)
for name in ['status','stop']:sub.add_parser(name).add_argument('--output',type=Path,required=True)
a=p.parse_args();out=a.output.resolve();assert out.is_relative_to(R/'log'),'Evidence output must be within the development log tree'
if a.command=='start':
 if a.frozen is None and os.environ.get('CONTINUOUS_FINAL_CANDIDATE') and Path(os.environ['CONTINUOUS_FINAL_CANDIDATE']).is_file():a.frozen=Path(os.environ['CONTINUOUS_FINAL_CANDIDATE'])
 session=Path(os.environ['CONTINUOUS_SESSION_FILE']);window=json.loads(session.read_text())
 if window['status']!='active':
  session=out.parent/(out.name+'_bounded_session.json');assert not session.exists() and not out.exists();session.parent.mkdir(parents=True,exist_ok=True);now=time.time();session.write_text(json.dumps({'status':'active','started_epoch':now,'last_trial_finish_epoch':now+a.seconds+300,'deadline_epoch':now+a.seconds+330,'scope':'one explicitly user-invoked future demo, no task budget renewal'},indent=2));os.environ['CONTINUOUS_SESSION_FILE']=str(session)
 args=[sys.executable,str(R/'tools/continuous/run.py'),'--output',str(out),'--layout',a.layout,'--seconds',str(a.seconds)]
 if a.gui:args.append('--gui')
 if a.no_record:args.append('--no-record')
 if a.frozen:args.extend(['--frozen',str(a.frozen.resolve())])
 code=subprocess.call(args,cwd=R)
 if code:raise SystemExit(code)
 run=json.loads((out/'run.json').read_text());raw=Path(run['raw_session']);state=json.loads((raw/'continuous_observer_result.json').read_text()) if (raw/'continuous_observer_result.json').exists() else {'status':'INCOMPLETE'}
 if state.get('status')!='COMPLETE':print('INCOMPLETE/FAILED:',state)
 check=subprocess.call([sys.executable,str(R/'tools/continuous_final/evaluate.py'),'--output',str(out)],cwd=R,stdout=(out/'verification_stdout.json').open('w'))
 report=out/'physical_acceptance_final_v1.json';passed=check==0 and report.exists() and json.loads(report.read_text())['full_continuous_strict_success']
 print('PHYSICAL_ACCEPTANCE', 'PASS' if passed else 'FAIL/UNKNOWN',report)
 raise SystemExit(0 if passed else 2)
if a.command=='status':
 for name in ['run.json','live_status.json','runner_owner.json']:
  if (out/name).exists():print(name,(out/name).read_text())
 raise SystemExit(0 if out.exists() else 1)
# Never signal a PID based on a stale file. Request the owned ROS supervisor to
# cancel its actual handles; backend finalizes video then cleans only its tree.
import psutil
owner=json.loads((out/'runner_owner.json').read_text());process=psutil.Process(owner['pid']);args=process.cmdline();cwd=Path(process.cwd());assert abs(process.create_time()-owner['create_time'])<.01 and cwd==R and any((cwd/v).resolve()==R/'tools/continuous/run.py' for v in args[1:] if v.endswith('.py')) and '--output' in args and (cwd/args[args.index('--output')+1]).resolve()==out,'Runner identity no longer matches; do not affect another process'
assert not (out/'run.json').exists(),'Mission already ended; no resume/reset supported'
(out/'stop.request').write_text(json.dumps({'requested_unix':time.time(),'source':'tracked user entrypoint'}));print('Safe stop requested; preserve incomplete outcome and wait for run.json:',out)
