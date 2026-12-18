#!/usr/bin/env python3
"""Report-only mission metrics from immutable raw clocks, poses and events."""
import json,csv,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/kitchen_objects_transport_delivery_v2';table=[]
def stamp(t):return float(t.get('sec',0))+float(t.get('nsec',t.get('nanosec',0)))*1e-9
for t in json.load(open(D/'trials.json')):
 if t['kind']!='mission' or t['status']!='finished':continue
 f=D/t['id'];s=Path(t['session']);accept=json.load(open(f/'placement_result.json'));v=json.load(open(f/'physical_result.json'));held=json.load(open(f/'held_model_audit.json'))['summary'];m=json.load(open(s/'manifest.json'));clock=np.array(json.load(open(s/'clock.json')));active=clock[clock[:,1]>=5];resources=json.load(open(s/'resources.json'));events=v['phase_events'];lift=next((e['wall'] for e in events if e['step']=='LIFT'),None);withdraw=next((e['wall'] for e in events if e['step']=='RETREAT'),None);obj=json.load(open(f/'object_timeseries.json'));liftrows=[r for r in obj if lift and withdraw and lift<=r['wall']<withdraw];init=next((r for r in obj if r['sim']>=5),None)
 dockfiles=sorted(s.glob('precision_dock_*.json'));dock=json.load(open(dockfiles[-1])) if dockfiles else {};enddock=next((e['wall'] for e in events if e['step']=='PREPARE_PLACE'),None);truth=json.load(open(s/'poses_ground_truth.json'));near=min(truth,key=lambda r:abs(r['wall']-enddock)) if enddock and truth else None;robot=next((x for x in near['data'] if x['name']=='mobile_manipulator'),None) if near else None;goal=dock.get('goal');p_error=y_error=None
 if robot and goal:
  p_error=math.hypot(robot['position']['x']-goal[0],robot['position']['y']-goal[1])*1000;q=robot['orientation'];yaw=Rotation.from_quat([q.get(k,0.) for k in ['x','y','z','w']]).as_euler('xyz')[2];y_error=math.degrees(abs(math.remainder(yaw-goal[2],2*math.pi)))
 early={};late={}
 for frame in truth:
  if stamp(frame['header']['stamp'])<5:continue
  for x in frame['data']:
   if x['name'] in ['salt_jar','mustard_bottle']:early.setdefault(x['name'],x['position']);late[x['name']]=x['position']
 other='salt_jar' if v['class']=='mustard_bottle' else 'mustard_bottle';other_movement=float(np.linalg.norm(np.array([late[other][k] for k in 'xyz'])-np.array([early[other][k] for k in 'xyz']))*1000) if other in early and other in late else None
 result={'id':t['id'],'class':v['class'],'arrangement':m['arrangement'],'source_commit':t['source_commit'],'behavior_library_sha256':t['behavior_library_sha256'],'tree_sha256':t['tree_sha256'],'method':m['method'],'strict_success':accept['full_mission_acceptance'],'wall_including_startup_cleanup_s':t['wall_seconds'],'mission_action_sim_s':(t['outcome']['finished_sim']-float(np.interp(events[0]['wall'],clock[:,0],clock[:,1]))) if t['outcome']['finished_sim'] else None,'average_rtf_after_sim5':float((active[-1,1]-active[0,1])/(active[-1,0]-active[0,0])) if len(active)>1 else None,'lift_origin_rise_before_carry_mm':(max(r['position'][2] for r in liftrows)-init['position'][2])*1000 if liftrows and init else None,'max_world_tilt_after_lift_deg':v['max_tilt_post_lift_deg'],'held_relative_axis_peak_deg':held.get('max_directed_axis_error_deg'),'held_centre_peak_mm':held.get('max_center_error_mm'),'held_radial_envelope_peak_mm':held.get('max_radial_required_mm'),'held_axial_envelope_peak_mm':held.get('max_axial_required_mm'),'delivery_gt_position_error_mm':p_error,'delivery_gt_yaw_error_deg':y_error,'delivery_gt_sample_wall_delta_s':abs(near['wall']-enddock) if near else None,'non_target_displacement_after_sim5_mm':other_movement,'post_stow_upright_sim_s':accept['post_retreat_sim_seconds'],'forbidden_robot_contacts':len(v['forbidden_contacts']),'container_wall_contacts':len(accept.get('container_wall_contact_records',[])),'cpu_mean_pct':float(np.mean([r['cpu_percent'] for r in resources])),'task_peak_rss_gib':max(r['task_sum_rss_bytes'] for r in resources)/2**30,'min_available_ram_gib':min(r['available_bytes'] for r in resources)/2**30};table.append(result)
(D/'full_mission_metrics.json').write_text(json.dumps(table,indent=2)+'\n')
if table:
 with (D/'full_mission_metrics.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(table[0]),lineterminator='\n');w.writeheader();w.writerows(table)
print(json.dumps(table,indent=2))
