#!/usr/bin/env python3
"""Audit existing Nav2 comparison; no planner/server launch and no result overwrite."""
import json,csv,hashlib,math
from pathlib import Path
import numpy as np,yaml
R=Path(__file__).resolve().parents[1];base=R/'docs/verification/stage4';out=base/'formal_resume_20261026';d=json.loads((base/'planners/checked_results.json').read_text());params=yaml.safe_load((base/'planners/parameters.yaml').read_text());summary=json.loads((base/'planners/summary.json').read_text())
for pair in set(x['pair'] for x in d['rows']):
 rows=[x for x in d['rows'] if x['pair']==pair];assert len(rows)==6 and len({str(x['start']) for x in rows})==1 and len({str(x['goal']) for x in rows})==1
for r in summary:
 rows=[x for x in d['rows'] if x['pair']==r['pair'] and x['planner']==r['planner']];r['start']=rows[0]['start'];r['goal']=rows[0]['goal'];r['footprint_rejected_samples_max']=max(x['independent_footprint_check']['occupied_or_outside_states'] for x in rows);r['physical_navigation_trials_for_this_planner_benchmark']=0
mp=R/'src/mobile_manipulator_gazebo/config/kitchen_stage1.yaml';mc=yaml.safe_load(mp.read_text());image=mp.parent/mc['image'];result={'rows':summary,'requests':len(d['rows']),'successful_returned_paths':sum(x['error_code']==0 for x in d['rows']),'no_new_planning_requests':True,'map_yaml_sha256':hashlib.sha256(mp.read_bytes()).hexdigest(),'map_image_sha256':hashlib.sha256(image.read_bytes()).hexdigest(),'shared_costmap':params['global_costmap']['global_costmap']['ros__parameters'],'installed_parameters':params['planner_server']['ros__parameters'],'scope':'ComputePathToPose with explicit starts/goals, shared static map/footprint/inflation/tolerance. Navfn is 2D point-grid A*, Hybrid additionally enforces SE2 footprint and .6m turning radius. Not kinematically equivalent algorithms; timing is planning-only, not travel time. Independent audit evaluates reported path yaw, which Navfn largely leaves zero, not executed controller orientation. No physical Hybrid navigation tested.'}
(out/'planner_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
with (out/'planner_comparison.csv').open('w') as f:w=csv.DictWriter(f,lineterminator='\n',fieldnames=list(summary[0]));w.writeheader();w.writerows(summary)
print('Reused',len(d['rows']),'saved requests; identical paired starts/goals verified')
