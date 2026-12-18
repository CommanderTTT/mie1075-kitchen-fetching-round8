#!/usr/bin/env python3
"""OFFLINE prototype only. Not imported by ROS or enabled in any launch.
Associate a colour component only to a fully observed cap of a geometrically
valid body; never suppress an unexplained component or a second valid body.
"""
import numpy as np
from perception_stage2.core import color_candidates
from perception_stage2.kitchen_localize import localize_supported

def associate_bottle_components(image,depth,k,transform):
 candidates=color_candidates(image,'mustard_bottle');valid={};errors={}
 for i,c in enumerate(candidates):
  try:valid[i]=localize_supported(c,depth,k,transform)
  except ValueError as e:errors[i]=str(e)
 groups={i:[i] for i in range(len(candidates))};associations=[]
 for i,c in enumerate(candidates):
  if i in valid:continue # two valid body instances always remain distinct
  good=(c['mask']>0)&np.isfinite(depth)&(depth>.1)&(depth<3);yy,xx=np.nonzero(good)
  if len(xx)<40:continue
  z=depth[yy,xx];p=np.c_[(xx-k[2])*z/k[0],(yy-k[5])*z/k[4],z]@transform[:3,:3].T+transform[:3,3];matches=[]
  for body,pose in valid.items():
   cap=pose.get('cap_evidence')
   if not cap:continue # no fabricated cap or missing endpoint
   # Existing observed_cap plane band 2mm and fitted-centre tolerance4mm.
   # These do not change the runtime confidence/geometry/freshness guards.
   same=(abs(p[:,2]-cap['top_z'])<.002)&(np.linalg.norm(p[:,:2]-np.asarray(pose['position'])[:2],axis=1)<cap['radius_m']+.004)
   if same.mean()>=.95:matches.append((body,float(same.mean())))
  if len(matches)==1:
   body,fraction=matches[0];groups[body].append(i);del groups[i];associations.append({'fragment':i,'body':body,'depth_points':len(p),'cap_plane_and_radius_fraction':fraction,'original_rejection':errors.get(i)})
 return {'raw_component_count':len(candidates),'valid_body_indices':list(valid),'unexplained_component_indices':[i for i in groups if i not in valid],'instance_groups':list(groups.values()),'associated_instance_count':len(groups),'single_frame_instance_unambiguous':len(groups)==1 and next(iter(groups),-1) in valid,'associations':associations,'valid_body_poses':valid,'raw_bboxes':[c['bbox'] for c in candidates],'runtime_enabled':False,'scope':'diagnostic single-frame association only, not a live fresh-pose or execution verdict'}
