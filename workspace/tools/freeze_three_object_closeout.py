#!/usr/bin/env python3
"""Freeze actual installed inputs and a balanced18-case order; no simulation."""
import argparse,hashlib,json,os,pathlib,subprocess,datetime
from ament_index_python.packages import get_package_prefix
R=pathlib.Path(__file__).resolve().parents[1];D=pathlib.Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);p=argparse.ArgumentParser();p.add_argument('--cohort',required=True);p.add_argument('--scenarios',type=pathlib.Path,required=True);p.add_argument('--qualified',action='append',required=True);a=p.parse_args();sha=lambda p:hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest();assert not subprocess.check_output(['git','diff','--name-only','--','src'],text=True).strip();head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
qualified={}
for identifier in a.qualified:
 folder=D/identifier;records={n:json.load(open(folder/n)) for n in ['observation_verification.json','physical_result.json','placement_result.json','perception_use_audit.json','navigation_diagnostic.json'] if (folder/n).exists()}
 assert any(v.get('passed') or v.get('pickup_physical_acceptance') or v.get('focused_placement_acceptance') for v in records.values()),'No passed qualification: '+identifier
 qualified[identifier]={n:sha(folder/n) for n in records}
assert json.load(open(D/'perception_regression.json'))['passed'] and json.load(open(D/'node_guard_regression.json'))['passed']
rcroot=D/'release_candidates';rcroot.mkdir(exist_ok=True);out=rcroot/(a.cohort+'.json');assert not out.exists();scenes=json.load(open(a.scenarios));assert set(scenes)=={c+'/'+s for c in ['mustard_bottle','salt_jar','tea_box'] for s in ['A','B']};prefix=pathlib.Path(get_package_prefix('pick_place_orchestrator'));py=pathlib.Path(get_package_prefix('perception_stage2'))/'lib/python3.12/site-packages/perception_stage2';files=[]
files+=list(py.glob('*.py'))+[py/'kitchen_objects.json',prefix/'lib/libpick_place_orchestrator_lib.so',prefix/'lib/pick_place_orchestrator/orchestrator_node']
files+=list((prefix/'share/pick_place_orchestrator/launch').glob('*.py'))+list((prefix/'share/pick_place_orchestrator/behavior_trees').glob('kitchen_objects_three*.xml'))
files+=[R/'tools'/n for n in ['observe_overnight.py','three_object_navigation_prelude.py','run_grasp_stage3.py','run_three_object_trial.py','fetch_three_object.py','run_three_object_matrix.py','audit_closeout_perception_use.py']]
files+=list((R/'src/mobile_manipulator_gazebo/models/kitchen_objects').glob('*'))
for pkg in ['mobile_manipulator_moveit_config','mobile_manipulator_gazebo']:
 share=pathlib.Path(get_package_prefix(pkg))/'share'/pkg/'config'
 files += [p for p in share.glob('*') if p.is_file() and p.suffix in ['.yaml','.json','.srdf','.pgm']]
for folder in scenes.values():
 model=json.load(open(pathlib.Path(folder)/'manifest.json')).get('weights')
 if model:files.append(pathlib.Path(model))
files=[p.resolve() for p in files if p.is_file()];runtime={str(p):sha(p) for p in files};inputs={k:{n:sha(pathlib.Path(v)/n) for n in ['manifest.json','world.sdf','robot.urdf','nav2_params.yaml','bridge_config.yaml'] if (pathlib.Path(v)/n).exists()} for k,v in scenes.items()}
# Existing A/B conditions are reused, not simplified. Compare physical/Nav inputs
# to the exact previous final-v6 fixtures; perception source change is separate.
match={}
for key,folder in scenes.items():
 cls,layout=key.split('/');old=R/'log/three_object_completion'/('final_v6_'+cls+'_'+layout);match[key]={n:sha(pathlib.Path(folder)/n)==sha(old/n) for n in ['world.sdf','robot.urdf','nav2_params.yaml','bridge_config.yaml']};assert all(match[key].values()),'Scenario differs from preserved A/B inputs: '+key
orders=[[('mustard_bottle','B'),('salt_jar','A'),('tea_box','B'),('mustard_bottle','A'),('salt_jar','B'),('tea_box','A')],[('salt_jar','B'),('tea_box','A'),('mustard_bottle','B'),('salt_jar','A'),('tea_box','B'),('mustard_bottle','A')],[('tea_box','A'),('mustard_bottle','A'),('salt_jar','B'),('tea_box','B'),('mustard_bottle','B'),('salt_jar','A')]];trials=[]
for rep,order in enumerate(orders,1):
 for i,(cls,layout) in enumerate(order,1):trials.append({'id':a.cohort+'_R'+str(rep)+'_'+str(i).zfill(2)+'_'+cls+'_'+layout,'class':cls,'layout':layout,'repetition':rep,'gui':False,'scenario_seed':0,'planning_seed':1075,'physics_random_seed':None})
plan={'cohort':a.cohort,'source_commit':head,'scope':'First6 form functional coverage/rep1, thenrep2/3 only if6cellcoverage achieved. Allvalidfailures retained. Same fixed scenes/fresh servers, not claimed independent random samples. Formalcohort server-only (real GPU-backed wristRGBD/LiDAR unchanged); GUIstartup/client failure evidence retained separately. No change of renderingbackend/physics/sensorquality.','trials':trials};planpath=rcroot/(a.cohort+'_ORDER.json');assert not planpath.exists();planpath.write_text(json.dumps(plan,indent=2)+'\n')
f={'cohort':a.cohort,'source_commit':head,'frozen_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'baseline_two_object_commit':'316aae579aeeded3ec2cda519c4f3d296123b7d6','partial_success_source':'1a66e25e1962b6cd6beed9cb3ca407afacbe4ddc','qualified_evidence_sha256':qualified,'qualified_local_trials':a.qualified,'runtime_files':runtime,'scene_paths':scenes,'scene_inputs':inputs,'scene_manifests':{k:v['manifest.json'] for k,v in inputs.items()},'physical_navigation_inputs_equal_previous_layouts':match,'registry_sha256':sha(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'),'binary_library_sha256':sha(prefix/'lib/libpick_place_orchestrator_lib.so'),'full_tree_name':'kitchen_objects_three_full.xml','full_tree_sha256':sha(prefix/'share/pick_place_orchestrator/behavior_trees/kitchen_objects_three_full.xml'),'plan_file':str(planpath.resolve()),'plan_sha256':sha(planpath),'perception_routes':{'mustard_bottle':'explicit classical with depth-confirmed part association, nonce checked','salt_jar':'YOLOinitial/classicalclose, unchanged2classweights','tea_box':'classical green+observedcuboidface/support'},'acceptance_file':str((D/'ACCEPTANCE.json').resolve()),'acceptance_sha256':sha(D/'ACCEPTANCE.json')};out.write_text(json.dumps(f,indent=2)+'\n');(D/'FINAL_IMPLEMENTATION.json').write_text(json.dumps(f,indent=2)+'\n');print(out)
