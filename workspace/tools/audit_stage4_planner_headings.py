#!/usr/bin/env python3
"""Saved paths: reported yaw vs differential-drive tangent/in-place turns. No execution."""
import json,csv,math,hashlib
from pathlib import Path
import cv2,numpy as np,yaml
R=Path(__file__).resolve().parents[1];base=R/'docs/verification/stage4';out=base/'failure_analysis_20261026';source=base/'planners/checked_results.json';data=json.loads(source.read_text());mp=R/'src/mobile_manipulator_gazebo/config/kitchen_stage1.yaml';cfg=yaml.safe_load(mp.read_text());im=cv2.imread(str(mp.parent/cfg['image']),0);res=cfg['resolution'];origin=np.array(cfg['origin'][:2]);body=np.array([[.505,.36],[.505,-.36],[-.505,-.36],[-.505,.36]])
scene=json.loads((R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());projected=[]
for b in scene['boxes']:
 if b['model']=='ground_plane':continue
 x,y,_=b['center'];sx,sy,_=b['size'];poly=np.array([[x-sx/2,y-sy/2],[x+sx/2,y-sy/2],[x+sx/2,y+sy/2],[x-sx/2,y+sy/2]],np.float32);projected.append((b['id'],poly,poly.min(axis=0),poly.max(axis=0)))
def wrap(q):return (q+math.pi)%(2*math.pi)-math.pi
def audit(states):
 bad=[];unknown=0;first=None;count=0;geometric=0;geometry_first=None;max_area=0.
 for xy,q in states:
  count+=1;c,s=math.cos(q),math.sin(q);foot=body@np.array([[c,s],[-s,c]])+xy;ij=np.floor((foot-origin)/res).astype(int);ij[:,1]=im.shape[0]-1-ij[:,1];mask=np.zeros(im.shape,np.uint8);cv2.fillPoly(mask,[ij],1);outside=bool(np.any(ij<0) or np.any(ij[:,0]>=im.shape[1]) or np.any(ij[:,1]>=im.shape[0]));occ=int(np.count_nonzero((mask>0)&(im<65)));unk=int(np.count_nonzero((mask>0)&(im>=65)&(im<=200)));unknown+=bool(unk)
  overlaps=[]
  for name,poly,lo,hi in projected:
   if np.any(foot.max(axis=0)<lo) or np.any(foot.min(axis=0)>hi):continue
   area,_=cv2.intersectConvexConvex(foot.astype(np.float32),poly)
   if area>1e-10:overlaps.append(name);max_area=max(max_area,float(area))
  if overlaps:
   geometric+=1
   if geometry_first is None:geometry_first={'xy':list(map(float,xy)),'yaw':float(q),'collision_ids':overlaps}
  if outside or occ:
   bad.append(count)
   if first is None:first={'xy':list(map(float,xy)),'yaw':float(q),'occupied_map_cells':occ,'outside':outside}
 return {'states':count,'occupied_states':len(bad),'unknown_states':unknown,'pass':not bad and not unknown,'first_failure':first,'projected_scene_geometry_pass':geometric==0,'projected_geometry_intersecting_states':geometric,'first_projected_geometry_failure':geometry_first,'max_intersection_area_m2':max_area}
def interpolate(x0,x1,y0,y1):
 n=max(1,math.ceil(np.linalg.norm(x1-x0)/.025),math.ceil(abs(wrap(y1-y0))/math.radians(2)))
 return [(x0*(1-t)+x1*t,y0+wrap(y1-y0)*t) for t in np.linspace(0,1,n+1)]
# Every repetition has identical geometry; audit one and retain n=3 timing statistics.
unique_counts={}
for planner,pair in {(r['planner'],r['pair']) for r in data['rows']}:
 rr=[r for r in data['rows'] if r['planner']==planner and r['pair']==pair];hashes={hashlib.sha256(json.dumps([r['path_xy'],r['path_yaw']]).encode()).hexdigest() for r in rr};assert len(hashes)==1;unique_counts[planner+'/'+pair]=len(hashes)
rows=[];details=[]
# One unique saved path per planner/route; repeated requests are not new geometries.
for r in data['rows']:
 if r['repetition']!=1:continue
 xy=np.array(r['path_xy']);yaw=r['path_yaw'];reported=[]
 for i in range(len(xy)-1):reported.extend(interpolate(xy[i],xy[i+1],yaw[i],yaw[i+1]))
 report=audit(reported);assert report['pass']==r['independent_footprint_check']['pass']
 # Feasible-heading sensitivity for point-grid Navfn only, not a controller prediction.
 alternative=None
 if r['planner']=='AStar':
  tangents=[math.atan2(*(xy[i+1]-xy[i])[::-1]) if np.linalg.norm(xy[i+1]-xy[i])>1e-8 else (yaw[i]) for i in range(len(xy)-1)];states=[];heading=r['start'][2]
  for i,travel in enumerate(tangents):states.extend(interpolate(xy[i],xy[i],heading,travel));states.extend(interpolate(xy[i],xy[i+1],travel,travel));heading=travel
  states.extend(interpolate(xy[-1],xy[-1],heading,r['goal'][2]));alternative=audit(states)
 row={'planner':r['planner'],'route':r['pair'],'length_m':r['path_length_m'],'planning_ms_first_request':r['planning_time_ms'],'reported_yaw_footprint_pass':report['pass'],'reported_yaw_occupied_states':report['occupied_states'],'reported_projected_geometry_pass':report['projected_scene_geometry_pass'],'tangent_projected_geometry_pass':alternative['projected_scene_geometry_pass'] if alternative else None,'tangent_with_turns_pass':alternative['pass'] if alternative else None,'tangent_with_turns_occupied_states':alternative['occupied_states'] if alternative else None};rows.append(row);details.append({'row':row,'start':r['start'],'goal':r['goal'],'reported':report,'navfn_tangent_with_turns':alternative})
result={'repeated_request_unique_geometry_counts':unique_counts,'input_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'rows':details,'sampling':'25mm/2deg interpolation, same 1.01x.72m padded footprint and same raster map as prior audit. Cell rasterization is conservative and discretized.','geometry_scope':'Analytic convex intersection against the same projected boxes used by kitchen map generator (including upper/tabletop furniture). Still a conservative 2D projection and padded footprint, not robot-link/Gazebo contact checking.','scope':'No new planner actions/navigation. Navfn tangent profile includes in-place turns and exact requested start/goal yaw; hypothetical differential-drive realization, not executed controller behavior. Hybrid reported continuous SE2 path kept. Do not treat unmatched motion models as equal kinematic constraints.'}
(out/'planner_heading_audit.json').write_text(json.dumps(result,indent=2)+'\n')
with (out/'planner_heading_audit.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
print(json.dumps(rows,indent=2))
