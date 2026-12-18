#!/usr/bin/env python3
"""Class-specific RGB-D audit on opened historical frames; no inference tuning."""
import json,sys,collections
from pathlib import Path
import numpy as np,cv2
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.core import color_candidates,localize
from perception_stage2.active_geometry import cuboid_top,points
out=R/'docs/verification/stage4/active_vision_20261026';rows=[]
for r in json.load(open(R/'datasets/stage4_roi_v1/records.json')):
 gt=next((g for g in r['annotations'] if g['class']=='blue_box'),None)
 if gt is None:continue
 d=np.load(r['capture']);meta=json.load(open(r['frame_meta']));cs=color_candidates(d['rgb'],'blue_box');cr=[]
 for c in cs:
  valid=(c['mask']>0)&np.isfinite(d['depth'])&(d['depth']>.1)&(d['depth']<3);p,x,y=points(c,d['depth'],d['k'],d['transform'])
  cr.append({'bbox':c['bbox'],'valid_depth_fraction':float(valid.sum()/max(1,np.count_nonzero(c['mask']))),'z_span_p2_p98_mm':float(np.ptp(np.percentile(p[:,2],[2,98]))*1000),'image_border_contact':bool(np.any((x<3)|(y<3)|(x>=637)|(y>=477)))})
  for name,func in [('existing_localizer',localize),('complete_top',cuboid_top)]:
   try:cr[-1][name]=func(c,d['depth'],d['k'],d['transform'])
   except ValueError as e:cr[-1][name]={'reject':str(e)}
 rows.append({'sample':r['name'],'rgb_depth_source_stamps_match':meta['rgb_stamp']==meta['depth_stamp'],'visible_gt_quality':next(q for q in r['quality'] if q['class']=='blue_box'),'candidates':cr})
(out/'blue_diagnosis.json').write_text(json.dumps(rows,indent=2)+'\n');print('frames',len(rows),'old_rejects',collections.Counter(c['existing_localizer'].get('reject','OK') for r in rows for c in r['candidates']),'new_top_rejects',collections.Counter(c['complete_top'].get('reject','OK') for r in rows for c in r['candidates']))
