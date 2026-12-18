#!/usr/bin/env python3
"""Independent map footprint checks and report tables; not motion execution."""
import json,math,csv
from pathlib import Path
import cv2,numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1];p=ROOT/'docs/verification/stage4/planners';d=json.loads((p/'results.json').read_text());m=ROOT/'src/mobile_manipulator_gazebo/config/kitchen_stage1.yaml';cfg=yaml.safe_load(m.read_text());im=cv2.imread(str(m.parent/cfg['image']),0);res=cfg['resolution'];origin=np.array(cfg['origin'][:2]);body=np.array([[.505,.36],[.505,-.36],[-.505,-.36],[-.505,.36]])
for row in d['rows']:
 pts=np.array(row.get('path_xy',[]));yaw=row.get('path_yaw',[]);count=0;unknown=0;total=0
 if len(pts):
  states=[]
  for i in range(len(pts)-1):
   dy=(yaw[i+1]-yaw[i]+math.pi)%(2*math.pi)-math.pi;n=max(1,math.ceil(np.linalg.norm(pts[i+1]-pts[i])/.025),math.ceil(abs(dy)/math.radians(2)))
   states.extend((pts[i]*(1-t)+pts[i+1]*t,yaw[i]+dy*t) for t in np.linspace(0,1,n+1))
  for xy,q in states:
   R=np.array([[math.cos(q),-math.sin(q)],[math.sin(q),math.cos(q)]]);foot=body@R.T+xy;ij=np.floor((foot-origin)/res).astype(int);ij[:,1]=im.shape[0]-1-ij[:,1];mask=np.zeros(im.shape,np.uint8);cv2.fillPoly(mask,[ij],1);occupied=bool(np.any((mask>0)&(im<65)));unknown_region=bool(np.any((mask>0)&(im>=65)&(im<=200)));outside=bool(np.any(ij<0) or np.any(ij[:,0]>=im.shape[1]) or np.any(ij[:,1]>=im.shape[0]));count+=occupied or outside;unknown+=unknown_region;total+=1
 row['independent_footprint_check']={'states':total,'occupied_or_outside_states':count,'unknown_states':unknown,'pass':bool(total and not count and not unknown),'sampling':'position <=25mm and yaw <=2deg between samples; rasterized same padded1.01x.72m footprint; approximate map check, not physics/contact proof'}
(p/'checked_results.json').write_text(json.dumps(d,indent=2)+'\n')
summary=[]
for planner in ['AStar','Hybrid']:
 for pair in sorted({x['pair'] for x in d['rows']}):
  rr=[x for x in d['rows'] if x['planner']==planner and x['pair']==pair];ok=[x for x in rr if x.get('error_code')==0];summary.append({'planner':planner,'pair':pair,'requests':len(rr),'planning_success':len(ok),'footprint_valid':sum(x['independent_footprint_check']['pass'] for x in rr),'mean_length_m':float(np.mean([x['path_length_m'] for x in ok])) if ok else None,'median_planning_ms':float(np.median([x['planning_time_ms'] for x in ok])) if ok else None,'median_wall_latency_ms':float(np.median([x['wall_latency_ms'] for x in ok])) if ok else None})
(p/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
with (p/'summary.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=list(summary[0]),lineterminator='\n');w.writeheader();w.writerows(summary)
print(json.dumps(summary,indent=2))
