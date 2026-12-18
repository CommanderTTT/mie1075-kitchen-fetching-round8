#!/usr/bin/env python3
"""Read-only preservation / fixture audit; writes only the new campaign receipt."""
import json,hashlib,subprocess,xml.etree.ElementTree as E,os,psutil
from pathlib import Path
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/v2_validation_20261027';rows=json.load(open(D/'trials.json'));old=json.load(open(R/'docs/verification/stage4/overnight_reliability_speed/final_integrity.json'));checks={}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
checks['all_frozen24_raw_results_unchanged']=all(sha(Path(v['path']))==v['sha256'] for v in old['frozen_raw24'])
checks['formal_tables_unchanged']=all((R/p).read_bytes()==subprocess.check_output(['git','show','beaf1b9854a1141209b22b7febecf65bdb6c4f2c:'+p]) for p in ['docs/verification/stage4/expanded_20261026/'+n for n in ['expanded_metrics.csv','statistics.json','expanded_metrics.json']])
tags={n:subprocess.check_output(['git','rev-parse',n+'^{}'],text=True).strip() for n in ['stage3-physical-success-20261024','stage3-physical-tested-20261024','overnight-h12-original-physical-20261027','v2-accelerated-physical-success-20261027','v2-analytic-physical-success-20261027','v2-objectA-physical-success-20261027']}
checks['stage3_refs_unchanged']=tags['stage3-physical-success-20261024']=='a88eeadd3da5d4eb90e6f47534a00f24317a4203' and tags['stage3-physical-tested-20261024']=='4b9ac44a5ae7915e7284af6ebdca5c48e3e349d4'
checks['original_installed_binary_unchanged']=sha(R/'install/stage4/pick_place_orchestrator/lib/pick_place_orchestrator/orchestrator_node')==old['original_binary']
checks['original_scene_robot_nav_moveit_sources_unchanged']=not subprocess.check_output(['git','diff','beaf1b9854a1141209b22b7febecf65bdb6c4f2c','--','src/mobile_manipulator_gazebo','src/mobile_manipulator_description','src/mobile_manipulator_nav','src/mobile_manipulator_moveit_config','config/stage4'])
prior=json.load(open(R/'docs/verification/maintenance/migration_20261027/independent_copy_inventory.json'));weights={p:{'sha256':sha(R/p),'matches_prior':sha(R/p)==v['sha256']} for p,v in prior['weights'].items()};checks['all5_preserved_weight_hashes_match']=all(v['matches_prior'] for v in weights.values());datasets={};manifests={};start=json.load(open(D/'window.json'))['start_epoch']
for n,v in prior['datasets'].items():
 root=R/'datasets'/n;files=sorted(p for p in root.rglob('*') if p.is_file());manifest=[{'path':str(p.relative_to(root)),'bytes':p.stat().st_size,'sha256':sha(p)} for p in files];manifests[n]=manifest;datasets[n]={'files':len(files),'bytes':sum(x['bytes'] for x in manifest),'count_size_match_prior':len(files)==v['files'] and sum(x['bytes'] for x in manifest)==v['bytes'],'all_mtimes_before_task':all(p.stat().st_mtime<=start for p in files),'current_sha_manifest':'dataset_file_checksums.json','scope':'count/size/mtime compared to prior; per-file SHA recorded now, prior aggregate digest schema not assumed'}
checks['all8_dataset_counts_sizes_mtimes_preserved']=all(v['count_size_match_prior'] and v['all_mtimes_before_task'] for v in datasets.values());(D/'dataset_file_checksums.json').write_text(json.dumps(manifests,indent=2)+'\n')
def normal(path,robot=False):
 root=E.parse(path).getroot()
 if robot:
  for g in root.findall('gazebo'):
   for x in list(g):
    if x.tag=='plugin' and x.get('name')=='gz::sim::systems::JointStatePublisher':g.remove(x)
 else:
  w=root.find('world')
  for x in list(w):
   if x.tag=='physics':
    assert {c.tag for c in x}=={'max_step_size','real_time_factor'} and float(x.findtext('max_step_size'))==.001;w.remove(x)
   elif x.tag=='plugin' and x.get('name','').startswith('stage4::'):w.remove(x)
  for name in ['overview_camera','pick_camera','place_camera']:
   for g in w.findall(f"model[@name='{name}']/link"):
    for x in list(g.findall('sensor')):g.remove(x)
 def n(x):return [x.tag,dict(sorted(x.attrib.items())),(x.text or '').strip(),[n(c) for c in x]]
 return n(root)
pairs=[]
for a,b in [('M01_v2_openview_withdraw900','M02_original_matched_withdraw900'),('M03_v2_analytic_withdraw900','M04_original_analytic_matched'),('M05_v2_analytic_objectA','M06_original_analytic_objectA')]:
 aa=next(x for x in rows if x['id']==a);bb=next(x for x in rows if x['id']==b);pa=Path(aa['fixture']);pb=Path(bb['fixture']);pairs.append({'a':a,'b':b,'physical_world_equal_except_optional_cameras_target_rtf':normal(pa/'world.sdf')==normal(pb/'world.sdf'),'robot_equal_except_telemetry_plugins':normal(pa/'robot.urdf',True)==normal(pb/'robot.urdf',True),'same_source_commit':aa['source_commit']==bb['source_commit'],'same_control_binary':aa['orchestrator_binary_sha256']==bb['orchestrator_binary_sha256'],'same_docking_module':aa['docking_module']['sha256']==bb['docking_module']['sha256'],'same_tree':aa['behavior_tree_sha256']==bb['behavior_tree_sha256']})
checks['all_matched_pair_invariants']=all(all(v for k,v in pair.items() if k not in ['a','b']) for pair in pairs)
import yaml
sensor_pairs=[];scene_sync=[]
for row in rows:
 session=Path(row['session']);count=unequal=0
 for file in (session/'frames').glob('*.json'):
  q=json.load(open(file))
  if 'rgb_stamp' in q and 'depth_stamp' in q:count+=1;unequal+=q['rgb_stamp']!=q['depth_stamp']
 sensor_pairs.append({'id':row['id'],'saved_pairs':count,'unequal_source_stamps':unequal})
 if row['kind']=='mission':
  before=yaml.safe_load((session/'detach_before.yaml').read_text());after=yaml.safe_load((session/'detach_after.yaml').read_text());a=sum(x['object']['id']=='target_payload' for x in before['robot_state']['attached_collision_objects']);b=sum(x['object']['id']=='target_payload' for x in after['robot_state']['attached_collision_objects']);c=sum(x['id']=='target_payload' for x in after['world']['collision_objects']);scene_sync.append({'id':row['id'],'before_attached':a,'after_attached':b,'after_world':c,'aggregate_scene_joint_stamp':after['robot_state']['joint_state']['header']['stamp'],'counts_correct':a==1 and b==0 and c==1,'caveat':'aggregate joint stamp can be zero; these counts establish detach synchronization, not pose accuracy or atomic timestamp'})
checks['all_saved_rgb_depth_source_stamps_match']=sum(x['saved_pairs'] for x in sensor_pairs)>0 and not any(x['unequal_source_stamps'] for x in sensor_pairs)
checks['all6_release_scene_transition_counts_correct']=len(scene_sync)==6 and all(x['counts_correct'] for x in scene_sync)
cleanup=[]
for row in rows:
 p=Path(row['session'])/'result.json';j=json.load(open(p));cleanup.append({'id':row['id'],'remaining_owned':j['remaining_owned_processes'],'home_unchanged':j['HOME_unchanged'],'permission_scope_violations':j['permission_scope_violations']})
checks['all_owned_cleanup_and_home_scope_pass']=all(not v['remaining_owned'] and v['home_unchanged'] and not v['permission_scope_violations'] for v in cleanup)
active=[];zombies=[]
for p in psutil.process_iter(['pid','name','cmdline','status','create_time']):
 try:
  if p.info['name'] in ['ruby','gz','move_group','orchestrator_node','docking_node','perception_node','parameter_bridge','controller_server','planner_server','bt_navigator']:
   (zombies if p.info['status']=='zombie' else active).append(p.info)
 except psutil.NoSuchProcess:pass
j={'checks':checks,'tags':tags,'weights':weights,'datasets':datasets,'matched_pairs':pairs,'cleanup':cleanup,'saved_rgbd_pair_audit':sensor_pairs,'released_scene_audit':scene_sync,'active_ros_gazebo_matches':active,'zombie_matches_not_active':zombies,'scope':'Read-only audit; no protected workspace or backup modified. No process killed. No claim of fixing shutdown defects.'};(D/'final_integrity.json').write_text(json.dumps(j,indent=2)+'\n');assert all(checks.values()),checks;print(checks);print('active ROS/Gazebo matches',len(active),'zombies',len(zombies))
