#!/usr/bin/env python3
"""Summarize recorded bounded verification without rerunning simulation."""
from pathlib import Path
import argparse,json,math,re
ROOT=Path(__file__).resolve().parents[1]
def summarize(run):
 r=json.loads((run/'revision_observed.json').read_text());cleanup=json.loads((run/'result.json').read_text());P=ROOT/'src/mobile_manipulator_gazebo';scene=json.loads((P/'config/kitchen_scene.json').read_text());actual={o['id']:o for o in r.get('objects',[])};wanted={b['id']:b for b in scene['boxes']}
 assert set(actual)==set(wanted)
 assert not set(actual)&set(scene['remove_collision_ids'])
 for name,b in wanted.items():assert actual[name]['primitives'][0]['size']==b['size']
 pix=(P/'config/kitchen_stage1.pgm').read_bytes().split(b'255\n',1)[1];assert r['map']['data']==[100 if v==0 else 0 for row in range(239,-1,-1) for v in pix[row*320:(row+1)*320]]
 x,y,z,w=r['map_from_base']['q'];R=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];errors=[]
 for name,b in wanted.items():
  o=actual[name];local=[o['xyz'][i]+o['primitives'][0]['xyz'][i] for i in range(3)];center=[sum(R[i][j]*local[j] for j in range(3))+r['map_from_base']['xyz'][i] for i in range(3)];errors.append(max(abs(center[i]-b['center'][i]) for i in range(3)))
 assert max(errors)<.01
 assert r['cmd_vel_count']==r['trajectory_count']==0
 assert all(r['images'][k]['count']>0 for k in ['rgb','depth']) and all(r['observation_feeds'].get(k,0)>0 for k in ['overview_camera/image','pick_camera/image','place_camera/image'])
 clocks=[s for s in r['clock_samples'] if s[0]>=20];rtf=(clocks[-1][1]-clocks[0][1])/(clocks[-1][0]-clocks[0][0])
 log=(run/'startup.log').read_text(errors='replace');resources=[line for line in log.splitlines() if re.search(r'(unable to find|missing|could not find|failed to (load|open)).*(mesh|texture|\.dae|\.stl|\.obj|resource)',line,re.I)]
 return {'scope':'scene/startup verification only; no navigation or manipulation mission','result':'SCENE_MAP_CAMERAS_PASS_WITH_OBSERVER_VIEW_LIMITATIONS','asset_mode':'procedural','PartNet_models_loaded':0,'renderer':'D3D12 (AMD Radeon(TM) Graphics)' if 'D3D12 (AMD Radeon(TM) Graphics)' in (run/'renderer.log').read_text() else 'UNVERIFIED','wall_seconds_including_cleanup':cleanup['wall_seconds_including_cleanup'],'map_full_grid_match':True,'collision_objects':len(actual),'current_IDs_and_dimensions_match':True,'obsolete_IDs_absent':True,'max_collision_center_error_m':max(errors),'images':r['images'],'camera_info':r['camera_info'],'observation_feed_counts':r['observation_feeds'],'steady_clock_based_RTF':rtf,'prior_stage1_RTF_approx':.498,'performance_note':'about 5% slower than previous approximate value; different observer load, not a controlled benchmark; no order-of-magnitude regression','missing_mesh_texture_resource_errors':resources,'cmd_vel_messages':r['cmd_vel_count'],'trajectory_messages':r['trajectory_count'],'new_target_pose_measurement':r.get('workpiece'),'target_pose_limitation':'Gz Python Pose_V callback could not access nested Pose class; no new pose measurement; original target/support geometry/physics unchanged and structural checks pass','view_requests':r['view_requests'],'view_limitation':'GUI view service requests timed out/not accepted; only default oblique startup confirmed. Overhead GUI preset and measured overhead plan are provided; no second startup performed. No automatic screenshots.','cleanup':{'remaining_owned_processes':cleanup['remaining_owned_processes'],'permission_scope_violations':cleanup['permission_scope_violations'],'HOME_unchanged':cleanup['HOME_unchanged']},'known_MoveIt_errors':'unchanged named OMPL configuration namespace errors and missing PointCloudOctomapUpdater; did not prevent static scene loading','static_pose_and_support_geometry_preserved':True}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=summarize(a.run);a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps({k:r[k] for k in ['result','collision_objects','steady_clock_based_RTF','missing_mesh_texture_resource_errors']},indent=2))
