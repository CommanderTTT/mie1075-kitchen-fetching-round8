#!/usr/bin/env python3
"""Final non-destructive preservation/provenance/evidence audit. No simulation."""
import hashlib,json,os,subprocess
from pathlib import Path
R=Path(__file__).resolve().parents[1];D=Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);before=json.load(open(D/'preservation_before.json'));sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();checks={};details={}
for tag,old in before['refs_raw_objects_unchanged'].items():checks['preserved_ref_'+tag]=subprocess.check_output(['git','rev-parse','refs/tags/'+tag],text=True).strip()==old
checks['preserved_tea_salt_partial_success']=subprocess.check_output(['git','rev-parse','tea-salt-initial-fetch-physical-20261028^{}'],text=True).strip()=='1a66e25e1962b6cd6beed9cb3ca407afacbe4ddc'
for file,record in before['frozen24'].items():checks['frozen24_'+file]=sha(R/file)==record['sha256']
weight=before['trained_weight'];checks['old_trained_model_unchanged']=sha(weight['path'])==weight['sha256']
freeze=json.load(open(D/'FINAL_IMPLEMENTATION.json'));checks['runtime_hashes_match']=all(sha(p)==v for p,v in freeze['runtime_files'].items());checks['acceptance_unchanged']=sha(freeze['acceptance_file'])==freeze['acceptance_sha256'];checks['verifiers_unchanged']=all(sha(R/'tools'/p)==v for p,v in json.load(open(freeze['acceptance_file']))['verifier_sha256'].items());checks['object_geometry_and_physics_source_unchanged']=not subprocess.check_output(['git','diff','--name-only','1a66e25','HEAD','--','src/mobile_manipulator_gazebo/models','src/mobile_manipulator_description','src/mobile_manipulator_gazebo/worlds','src/mobile_manipulator_moveit_config/config'],text=True).strip()
trials=json.load(open(D/'trials.json'));successes=[]
for t in trials:
 f=D/t['id']/'full_acceptance.json'
 if not f.exists() or not json.load(open(f)).get('three_object_initial_point_acceptance'):continue
 s=Path(t['session']);checks['success_no_independent_abort_'+t['id']]=not(s/'physical_abort.json').exists();request_audit=D/t['id']/'perception_use_audit.json';checks['success_fresh_request_correlation_'+t['id']]=request_audit.exists() and bool(json.load(open(request_audit)).get('passed'));required=['clock.json','poses_ground_truth.json','contacts.json','container_contacts.json','joint_states.json','controller_states.json','execution_trajectories.json','accepted_targets.json','target_requests.json','feedback.json','initial_request.json','navigation_events.jsonl','outcome.json','process_events.jsonl','shutdown_signals.json'];files={n:sha(s/n) if (s/n).exists() else None for n in required};checks['success_raw_files_'+t['id']]=all(files.values());successes.append({'trial':t['id'],'cohort':t.get('cohort'),'control_source':t.get('control_source_commit'),'raw_session':str(s),'files_sha256':files,'full_acceptance_sha256':sha(f)})
result={'passed':all(checks.values()),'checks':checks,'verified_full_successes':successes,'current_branch':subprocess.check_output(['git','branch','--show-current'],text=True).strip(),'head_at_audit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'frozen_control_source':freeze['source_commit'],'scope':'Read-only local audit. Raw data retained under log/; selected evidence tracked. No build, simulation, remote push or protected backup write.'};(D/'FINAL_AUDIT.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({'passed':result['passed'],'checks':checks,'verified_full_success_count':len(successes)},indent=2))

raise SystemExit(0 if result["passed"] else 2)
