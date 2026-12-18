#!/usr/bin/env python3
"""Offline comparison of candidate fixtures against measured baseline."""
import json,subprocess,hashlib,xml.etree.ElementTree as E
from pathlib import Path
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/overnight_reliability_speed';xs=json.load(open(D/'trials.json'))
a=Path(next(x['fixture'] for x in xs if x['id']=='B00_original_active'));b=Path(next(x['fixture'] for x in xs if x['id']=='P02_v3_static_15'))
def normalized(path,robot=False):
 root=E.parse(path).getroot()
 if robot:
  for g in root.findall('gazebo'):
   for x in list(g):
    if x.tag=='plugin' and x.get('name')=='gz::sim::systems::JointStatePublisher':g.remove(x)
 else:
  w=root.find('world')
  for x in list(w):
   if x.tag=='physics' or (x.tag=='plugin' and x.get('name','').startswith('stage4::')):w.remove(x)
  for name in ['overview_camera','pick_camera','place_camera']:
   for link in w.findall(f"model[@name='{name}']/link"):
    for s in list(link.findall('sensor')):link.remove(s)
 def n(x):return [x.tag,dict(sorted(x.attrib.items())),(x.text or '').strip(),[n(c) for c in x]]
 return n(root)
checks={'world_geometry_contact_sensor_parameters_equal_except_observation_cameras':normalized(a/'world.sdf')==normalized(b/'world.sdf'),'robot_dynamics_controllers_sensors_equal_except_telemetry_plugins':normalized(a/'robot.urdf',True)==normalized(b/'robot.urdf',True),'source_step_size_seconds':.001,'candidate_step_size_seconds':float(E.parse(b/'world.sdf').findtext('world/physics/max_step_size'))}
tags={n:subprocess.check_output(['git','rev-parse',n+'^{}'],text=True).strip() for n in ['stage3-physical-success-20261024','stage3-physical-tested-20261024']}
files=['docs/verification/stage4/expanded_20261026/'+n for n in ['expanded_metrics.csv','statistics.json','expanded_metrics.json']];frozen={}
for name in files:
 v=(R/name).read_bytes();old=subprocess.check_output(['git','show','a12ef370ee717ec4097ce15e675029a043bd6ea2:'+name]);frozen[name]={'sha256':hashlib.sha256(v).hexdigest(),'equal_to_preserved_session_start':v==old}
j={'checks':checks,'stage3_success_refs':tags,'frozen24':frozen,'baseline_fixture':str(a),'candidate_fixture':str(b),'scope':'Does not establish dynamic physical equivalence; separately qualified by trials.'};(D/'invariants.json').write_text(json.dumps(j,indent=2)+'\n');print(json.dumps(j,indent=2))
assert all(v for k,v in checks.items() if k.endswith('cameras') or k.endswith('plugins'));assert checks['candidate_step_size_seconds']==.001;assert all(x['equal_to_preserved_session_start'] for x in frozen.values())
