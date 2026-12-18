#!/usr/bin/env python3
"""Negative evidence tests derived from a real no-motion readiness probe.
Mutated copies are test fixtures only, never substituted into a mission record.
"""
import copy,hashlib,json,sys,tempfile
from pathlib import Path
R=Path(__file__).resolve().parents[2];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.readiness_evidence import validate_readiness
raw=Path(sys.argv[1]);original=json.loads((raw/'initial_readiness.json').read_text());events=[json.loads(l) for l in (raw/'continuous_events.jsonl').read_text().splitlines()];initial=next(e for e in events if e['event']=='initial_state');spec=original['configuration'];inputs=(raw/'initial_joint_inputs.jsonl').read_text();cases=[]
def run(name,change=None,expected=False,missing=None):
 with tempfile.TemporaryDirectory(prefix='readiness_negative_') as temp:
  folder=Path(temp);snap=copy.deepcopy(original);event=copy.deepcopy(initial)
  if change:change(snap,event)
  file=folder/'initial_readiness.json';file.write_text(json.dumps(snap,indent=2));event['readiness_snapshot_sha256']=hashlib.sha256(file.read_bytes()).hexdigest();(folder/'initial_joint_inputs.jsonl').write_text(inputs)
  if missing:(folder/missing).unlink()
  result=validate_readiness(folder,event,spec,event['mission_id']);cases.append({'name':name,'expected':expected,'actual':result['passed'],'failures':result['failures'],'passed':result['passed']==expected});assert cases[-1]['passed'],cases[-1]
run('unmodified prospective real input replay',expected=True)
run('snapshot missing',missing='initial_readiness.json');run('source input evidence missing',missing='initial_joint_inputs.jsonl')
run('missing finger',lambda s,e:s['joint_window']['joints'].pop(spec['fingers'][0]))
run('wheel-only snapshot',lambda s,e:s['joint_window'].update(joints={}))
run('stale required arm',lambda s,e:s['joint_window']['joints'][spec['arm'][0]].update(source_sim=s['captured_sim']-.501))
run('incoherent partial state',lambda s,e:s['joint_window']['joints'][spec['arm'][0]].update(source_sim=s['captured_sim']-.3))
run('clock reset',lambda s,e:s['joint_window'].update(clock_epoch=1))
run('unknown velocity cannot establish stopped',lambda s,e:s['joint_window']['joints'][spec['arm'][0]].update(velocity=None))
run('moving initial arm',lambda s,e:s['joint_window']['joints'][spec['arm'][0]].update(velocity=.201))
run('future TF',lambda s,e:s['tf']['map<-base_footprint']['transform']['header']['stamp'].update(sec=999999))
run('missing controller',lambda s,e:s['controllers'].pop('gripper_controller'))
run('ambiguous controller publisher authority',lambda s,e:s['publishers'].append(next(copy.deepcopy(p) for p in s['publishers'] if p['node']=='joint_state_broadcaster')))
run('initial attached object',lambda s,e:s.update(attached_ids=['payload_mustard_bottle']))
run('initial old world payload',lambda s,e:s['world_ids'].append('payload_salt_jar'))
run('post-start snapshot',lambda s,e:s.update(captured_monotonic=e['monotonic']+.001))
run('wrong mission correlation',lambda s,e:s.update(mission_id='another_mission'))
run('cached values cannot replace actual input replay',lambda s,e:s['joint_window']['joints'][spec['arm'][0]].update(position=.001))
print(json.dumps({'passed':all(v['passed'] for v in cases),'cases':cases,'fixture':'S05 online no-motion probe, independent copied negative fixtures only'},indent=2))
