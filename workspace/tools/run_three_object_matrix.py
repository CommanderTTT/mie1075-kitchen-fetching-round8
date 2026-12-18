#!/usr/bin/env python3
"""Finite frozen-case runner. Fresh server each time, durable results, stop on failure.
Resuming preserves finished failures; it never silently retries a failed trial ID.
"""
import argparse,hashlib,json,os,pathlib,subprocess,sys
R=pathlib.Path(__file__).resolve().parents[1];D=pathlib.Path(os.environ.get('THREE_OBJECT_EVIDENCE_ROOT',str(R/'docs/verification/three_object_completion_20261028'))).resolve();L=pathlib.Path(os.environ.get('THREE_OBJECT_LOG_ROOT',str(R/'log/three_object_completion'))).resolve();p=argparse.ArgumentParser();p.add_argument('--case',action='append',help='ID:class:layout[:repetition]');p.add_argument('--plan-file',type=pathlib.Path);p.add_argument('--through-repetition',type=int,default=3);p.add_argument('--stop-after',type=int);p.add_argument('--seconds',type=int,default=850);a=p.parse_args();assert bool(a.case)!=bool(a.plan_file),'Specify finite explicit cases OR frozen plan';freeze=json.load(open(D/'FINAL_IMPLEMENTATION.json'));sha=lambda f:hashlib.sha256(pathlib.Path(f).read_bytes()).hexdigest();L.mkdir(parents=True,exist_ok=True)

def validate():
 head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
 if head!=freeze['source_commit']:
  assert subprocess.run(['git','merge-base','--is-ancestor',freeze['source_commit'],head]).returncode==0,'Unrelated source history'
  assert not subprocess.check_output(['git','diff','--name-only',freeze['source_commit'],head,'--','src'],text=True).strip(),'Control source differs from frozen candidate'
 assert not subprocess.check_output(['git','diff','--name-only','--','src'],text=True).strip(),'Uncommitted control source'
 if freeze.get('runtime_files'):
  for name,digest in freeze['runtime_files'].items():assert sha(name)==digest,'Frozen runtime file changed: '+name
 else:
  prefix=R/os.environ.get('THREE_OBJECT_INSTALL_BASE','install/three_object_completion')/'pick_place_orchestrator';assert sha(prefix/'lib/libpick_place_orchestrator_lib.so')==freeze['binary_library_sha256'];assert sha(prefix/'share/pick_place_orchestrator/behavior_trees'/freeze.get('full_tree_name','kitchen_objects_loaded_full_v2.xml'))==freeze['full_tree_sha256']
 assert sha(R/'src/perception_stage2/perception_stage2/kitchen_objects.json')==freeze['registry_sha256']
 if freeze.get('acceptance_file'):
  assert sha(freeze['acceptance_file'])==freeze['acceptance_sha256']
  for name,digest in json.load(open(freeze['acceptance_file']))['verifier_sha256'].items():assert sha(R/'tools'/name)==digest,'Acceptance verifier changed'

validate()
if a.plan_file:
 planpath=a.plan_file.resolve();assert sha(planpath)==freeze['plan_sha256'] and str(planpath)==freeze['plan_file'],'Experiment order differs from frozen declaration';cases=[x for x in json.load(open(planpath))['trials'] if x['repetition']<=a.through_repetition]
else:
 cases=[]
 for text in a.case:
  values=text.split(':');identifier,cls,arr=values[:3];cases.append({'id':identifier,'class':cls,'layout':arr,'repetition':int(values[3]) if len(values)>3 else 0,'gui':False})
assert len({v['id'] for v in cases})==len(cases);new=0
for case in cases:
 identifier,cls,arr=case['id'],case['class'],case['layout'];assert cls in ['mustard_bottle','salt_jar','tea_box'] and arr in ['A','B'];trials=json.load(open(D/'trials.json'));existing=next((t for t in trials if t['id']==identifier),None)
 if existing:
  assert existing['status']=='finished','Existing unfinished trial: recover saved state/processes before resuming';print('PRESERVE finished trial, no automatic retry:',identifier,flush=True);continue
 validate()
 if a.plan_file and case['repetition']>1:
  wins=[]
  for t in trials:
   f=D/t['id']/'full_acceptance.json'
   if t.get('cohort')==freeze.get('cohort') and f.exists() and json.load(open(f)).get('three_object_initial_point_acceptance'):
    m=json.load(open(pathlib.Path(t['fixture'])/'manifest.json'));wins.append((m['target_class'],m['arrangement']))
  assert len(set(wins))==6,'Do not start repeats before six-cell functional coverage'
 fixture=pathlib.Path(freeze['scene_paths'][cls+'/'+arr]);assert sha(fixture/'manifest.json')==freeze['scene_manifests'][cls+'/'+arr]
 for name,digest in freeze.get('scene_inputs',{}).get(cls+'/'+arr,{}).items():assert sha(fixture/name)==digest,'Scene input changed: '+name
 env=os.environ.copy();env['THREE_OBJECT_COHORT_ID']=freeze.get('cohort','formal');env['THREE_OBJECT_CONTROL_SOURCE']=freeze['source_commit'];cmd=[sys.executable,str(R/'tools/fetch_three_object.py'),'--target',cls,'--arrangement',arr,'--mode','mission','--campaign-dir',str(D),'--fixture',str(fixture),'--output',str(L/identifier),'--seconds',str(a.seconds),'--repetition',str(case['repetition'])]
 cmd.append('--gui' if case.get('gui') else '--headless');print('START',identifier,cls,arr,'repetition',case['repetition'],flush=True)
 with (L/(identifier+'_matrix_entry.log')).open('w') as f:code=subprocess.run(cmd,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
 trial=next((t for t in json.load(open(D/'trials.json')) if t['id']==identifier),None);out=D/identifier;out.mkdir(exist_ok=True);acceptfile=out/'full_acceptance.json';accepted=None;error=None
 if acceptfile.exists():
  try:accepted=json.load(open(acceptfile))['three_object_initial_point_acceptance']
  except (ValueError,KeyError) as e:error=str(e)
 else:error='Missing combined physical acceptance; inspect entry/driver logs'
 if trial and trial.get('session'):
  with (L/(identifier+'_extra_audits.log')).open('w') as f:
   for tool in ['audit_three_held_relative.py','audit_closeout_perception_use.py']:subprocess.run([sys.executable,str(R/'tools'/tool),'--id',identifier],env=env,stdout=f,stderr=subprocess.STDOUT)
 record={'trial':identifier,'cohort':freeze.get('cohort'),'control_source_commit':freeze['source_commit'],'source_commit':trial.get('source_commit') if trial else None,'entry_exit':code,'strict_acceptance':accepted,'evidence_error':error,'raw_session':trial.get('session') if trial else None};tmp=out/'matrix_outcome.tmp';tmp.write_text(json.dumps(record,indent=2)+'\n');tmp.replace(out/'matrix_outcome.json')
 subprocess.run([sys.executable,str(R/'tools/summarize_three_object_cohort.py')],env=env,check=True,stdout=subprocess.DEVNULL)
 with (D/'PROGRESS.md').open('a') as f:f.write('\nFormal '+identifier+' / '+cls+'/'+arr+' / rep'+str(case['repetition'])+': strict_acceptance='+str(accepted)+', evidence_error='+str(error)+', raw='+str(record['raw_session'])+'; artifact frozen.\n')
 print('FINISH',identifier,'accepted',accepted,'error',error,flush=True);new+=1
 if accepted is not True:print('STOP: preserve failure/incomplete evidence and diagnose before new launch',flush=True);break
 if a.stop_after and new>=a.stop_after:break
