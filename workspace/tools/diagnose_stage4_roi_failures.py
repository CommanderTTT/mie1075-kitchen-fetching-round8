#!/usr/bin/env python3
"""Old opened test is diagnostic only. Candidate geometry, never optimization labels."""
import sys,json,collections
from pathlib import Path
import cv2,numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.core import localize
out=R/'docs/verification/stage4/roi_geometry_20261026';old=json.loads((out/'previous_14_diagnostic.json').read_text());records={r['name']:r for r in json.loads((R/'datasets/stage4_taskview_v1/records.json').read_text())};rows=[]
for row in old:
 r=records[row['sample']];d=np.load(r['capture']);gt=next(g for g in r['annotations'] if g['class']=='yellow_cylinder');image=d['rgb'].copy();cand=[]
 for c in row['detections']:
  x,y,w,h=c['bbox'];mask=np.zeros(d['depth'].shape,np.uint8);mask[y:y+h,x:x+w]=255;valid=(mask>0)&np.isfinite(d['depth'])&(d['depth']>.1)&(d['depth']<3);yy,xx=np.nonzero(valid);z=d['depth'][yy,xx].astype(float);near=abs(z-(np.bincount(np.floor(z/.04).astype(int)).argmax()+.5)*.04)<.12;pts=np.column_stack(((xx[near]-d['k'][2])*z[near]/d['k'][0],(yy[near]-d['k'][5])*z[near]/d['k'][4],z[near]))@d['transform'][:3,:3].T+d['transform'][:3,3];span=float(np.ptp(np.percentile(pts[:,2],[2,98]))) if len(pts) else None
  try:geometry=localize({**c,'mask':mask},d['depth'],d['k'],d['transform'])
  except ValueError as e:geometry={'reject':str(e)}
  cand.append({'bbox':c['bbox'],'confidence':c['confidence'],'valid_depth_fraction':float(valid.sum()/max(1,w*h)),'depth_mode_foreground_points':len(pts),'z_span_m':span,'observed_p995_z_m':float(np.percentile(pts[:,2],99.5)) if len(pts) else None,'true_top_z_m_evaluation_only':gt['position_base'][2]+.2,'top_endpoint_gap_mm_evaluation_only':float((gt['position_base'][2]+.2-np.percentile(pts[:,2],99.5))*1000) if len(pts) else None,'geometry':geometry});cv2.rectangle(image,(x,y),(x+w,y+h),(0,0,255),1)
 x0,y0,x1,y1=map(int,gt['bbox_xyxy']);cv2.rectangle(image,(x0,y0),(x1,y1),(0,255,255),1);cv2.imwrite(str(out/(row['sample']+'_diagnostic.png')),image);meta=json.loads(Path(r['frame_meta']).read_text());rows.append({'sample':row['sample'],'failure_status':row['status'],'rejections':row['rejections'],'truth_visible_box':gt['bbox_xyxy'],'visibility_quality':next(q for q in r['quality'] if q['class']=='yellow_cylinder'),'rgb_stamp':meta.get('rgb_stamp'),'depth_stamp':meta.get('depth_stamp'),'candidates':cand})
(out/'failure_geometry_detail.json').write_text(json.dumps(rows,indent=2)+'\n');print(collections.Counter(r['failure_status'] for r in rows))
