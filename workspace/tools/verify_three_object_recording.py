#!/usr/bin/env python3
"""Reverify ONE existing raw recording using unchanged physical/initial-point gates.
No simulation, no new mission, no alteration of the frozen cohort or raw data.
"""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
R=Path(__file__).resolve().parents[1]
reference=Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT'])/'ACCEPTANCE.json'
assert reference.exists(),'Source the documented frozen environment for acceptance provenance'
acceptance=json.load(open(reference))
for name,digest in acceptance['verifier_sha256'].items():assert hashlib.sha256((R/'tools'/name).read_bytes()).hexdigest()==digest,'Acceptance verifier changed: '+name
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True,help='Recorded fetch output directory containing session.json');p.add_argument('--report-dir',type=Path);a=p.parse_args();folder=a.output.resolve();assert folder.is_relative_to(R/'log');s=Path(json.load(open(folder/'session.json'))['session']).resolve();assert s.is_relative_to(R/'log/grasp_stage3/runtime');snapshot=json.load(open(s/'source_snapshot.json'));source=snapshot['head'];key='src/perception_stage2/perception_stage2/kitchen_objects.json';expected=snapshot['sha256'].get(key);assert expected and hashlib.sha256((R/key).read_bytes()).hexdigest()==expected,'Current class registry differs from recorded source; restore matching source before re-evaluation'
report=a.report_dir.resolve() if a.report_dir else R/'docs/verification/three_object_demonstrations'/(folder.name+'_'+str(time.time_ns()));assert report.is_relative_to(R/'docs/verification') and not report.exists();report.mkdir(parents=True);identifier=folder.name
trial={'id':identifier,'kind':'mission','session':str(s),'source_commit':source,'status':'finished','recording_reverification_only':True};(report/'trials.json').write_text(json.dumps([trial],indent=2)+'\n');env=os.environ.copy();env['THREE_OBJECT_EVIDENCE_ROOT']=str(report)
with (report/'verification.log').open('w') as f:
 result=subprocess.run([sys.executable,str(R/'tools/verify_three_object_mission.py'),'--id',identifier],env=env,stdout=f,stderr=subprocess.STDOUT)
 if result.returncode:raise SystemExit('Verification tool failed: inspect '+str(report/'verification.log'))
 subprocess.run([sys.executable,str(R/'tools/audit_closeout_perception_use.py'),'--id',identifier],env=env,stdout=f,stderr=subprocess.STDOUT,check=True)
full=json.load(open(report/identifier/'full_acceptance.json'));request=json.load(open(report/identifier/'perception_use_audit.json'));passed=bool(full['three_object_initial_point_acceptance'] and request['passed'] and not(s/'physical_abort.json').exists());summary={'passed':passed,'recorded_output':str(folder),'raw_session':str(s),'recorded_source_commit':source,'acceptance_reference':str(reference),'physical_initial_point_acceptance':full['three_object_initial_point_acceptance'],'fresh_request_correlation':request['passed'],'scope':'Re-evaluation of one EXISTING recording, not a new mission or independent sample. No formal cohort ledger modified; same current acceptance tools, source class registry hash checked.'};(report/'REPORT.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2));print('Evidence:',report);raise SystemExit(0 if passed else 2)
