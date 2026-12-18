#!/usr/bin/env python3
"""Opened five failed observations: classify information and estimator failures."""
import sys,json,os
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config');os.environ['YOLO_AUTOINSTALL']='false'
from perception_stage2.core import YoloDetector,process
from perception_stage2.roi import RefinedDetector
from perception_stage2.active_geometry import points
from perception_stage2.bounded_box import improved_localize
old=json.load(open(R/'docs/verification/stage4/active_vision_20261026/independent_test/requests.json'));names={r['sample'] for r in old if r['class']=='blue_box' and r['method']=='class_yolo' and not r['accurate_20mm']};model=RefinedDetector(YoloDetector(str(R/'runs/stage4_taskview_v1/weights/best.pt')),'color');rows=[]
for r in json.load(open(R/'datasets/stage4_active_test_v1/records.json')):
 if r['name'] not in names:continue
 d=np.load(r['capture']);pred=model(d['rgb'],'blue_box');details=[]
 for c in pred:
  p,x,y=points(c,d['depth'],d['k'],d['transform']);details.append({'bbox':c['bbox'],'confidence':c['confidence'],'points':len(p),'height_span_m':float(np.ptp(p[:,2])),'border_points':int(((x<3)|(y<3)|(x>=637)|(y>=477)).sum()),'finite_depth_fraction':float(np.isfinite(d['depth'][c['mask']>0]).mean())})
 a=process(d['rgb'],d['depth'],d['k'],d['transform'],'blue_box',detector=model,localizer=improved_localize);gt=next(g for g in r['annotations'] if g['class']=='blue_box');rows.append({'sample':r['name'],'old':next(x for x in old if x['sample']==r['name'] and x['class']=='blue_box' and x['method']=='class_yolo'),'quality':r['quality'],'candidates':details,'improved':a,'error_mm':float(np.linalg.norm(np.array(a['position'])-gt['position_base'])*1000) if a['success'] else None,'source_sim':r['observation_sim'],'truth_time_delta':r['truth_minus_observation_sim']})
out=R/'docs/verification/stage4/blue_final_20261026';(out/'five_diagnostic.json').write_text(json.dumps(rows,indent=2)+'\n')
for row in rows:print(row['sample'],row['improved']['status'],row['improved'].get('rejections'),row['error_mm'])
