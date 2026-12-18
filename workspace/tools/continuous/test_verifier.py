#!/usr/bin/env python3
"""Negative controls on isolated copies of retained evidence; no robot commands."""
import json,os,tempfile,subprocess,sys,argparse
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
R=Path(__file__).resolve().parents[2];p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists();original=R/'log/continuous_stove_delivery/20261029_011738/P10_salt_initial_point';raw=Path(json.loads((original/'session.json').read_text())['session'])
def test(kind):
 folder=Path(tempfile.mkdtemp(prefix='continuous_negative_'));evidence=folder/'raw';evidence.mkdir();journal=evidence/'continuous_journal';journal.mkdir();(folder/'scene').symlink_to(original/'scene',target_is_directory=True)
 for f in raw.iterdir():
  if f.is_file():(evidence/f.name).symlink_to(f)
 for f in (raw/'continuous_journal').iterdir():
  if f.is_file():(journal/f.name).symlink_to(f)
 if kind=='no_opening':
  f=journal/'joints.jsonl';f.unlink();f.write_text('')
 if kind=='no_contacts':
  f=journal/'contacts.jsonl';f.unlink();f.write_text('')
 if kind=='outside_target':
  f=journal/'poses.jsonl';f.unlink();lines=[]
  for line in (raw/'continuous_journal/poses.jsonl').open():
   row=json.loads(line)
   if row['sim']>380:
    for obj in row['poses']:
     if obj['name']=='salt_jar':obj['position']['x']+=.050
   lines.append(json.dumps(row))
  f.write_text('\n'.join(lines)+'\n')
 (folder/'session.json').write_text(json.dumps({'session':str(evidence)}));env=os.environ.copy();env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1');q=subprocess.run([sys.executable,str(R/'tools/continuous/evaluate.py'),'--output',str(folder)],env=env,capture_output=True,text=True,timeout=30);assert q.returncode==0,q.stderr;result=json.loads((folder/'physical_acceptance_v2.json').read_text());g=result['per_object']['salt_jar']['gates'];expected={'no_opening':'measured_gripper_opening','no_contacts':'finger_contacts_both','outside_target':'xy_error_le20mm'}[kind];return {'case':kind,'expected_rejected_gate':expected,'passed':not g[expected] and not result['per_object']['salt_jar']['passed'],'temporary_copy':str(folder),'original_modified':False}
with ThreadPoolExecutor(max_workers=2) as pool:results=list(pool.map(test,['no_opening','no_contacts','outside_target']))
a.output.write_text(json.dumps({'test':'isolated negative controls, historical diagnostic data, no physics','passed':all(x['passed'] for x in results),'cases':results},indent=2));print(a.output);assert all(x['passed'] for x in results)
