#!/usr/bin/env python3
"""Old validation only; class-specific model development, no truth in inference."""
import os,sys,json,time
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config');os.environ['YOLO_AUTOINSTALL']='false'
from perception_stage2.core import process,color_candidates,YoloDetector
from perception_stage2.roi import RefinedDetector
from perception_stage2.active_geometry import class_localize
out=R/'docs/verification/stage4/active_vision_20261026';model=YoloDetector(str(R/'runs/stage4_taskview_v1/weights/best.pt'));det=RefinedDetector(model,'color');rows=[]
for r in json.load(open(R/'datasets/stage4_taskview_v1/records.json')):
 if r['split']!='val':continue
 d=np.load(r['capture'])
 for cls in ['yellow_cylinder','blue_box']:
  for method,detector in [('class_color',color_candidates),('class_yolo',det)]:
   a=process(d['rgb'],d['depth'],d['k'],d['transform'],cls,detector=detector,localizer=class_localize);gt=next((x for x in r['annotations'] if x['class']==cls),None);rows.append({'sample':r['name'],'method':method,'class':cls,'visible':bool(gt),'result':a,'error_mm':float(np.linalg.norm(np.array(a['position'])-gt['position_base'])*1000) if a['success'] and gt else None})
(out/'saved_validation.json').write_text(json.dumps(rows,indent=2)+'\n')
for method in ['class_color','class_yolo']:
 for cls in ['yellow_cylinder','blue_box']:
  rr=[r for r in rows if r['method']==method and r['class']==cls];print(method,cls,'valid',sum(r['result']['success'] for r in rr),'errors',[round(r['error_mm'],2) for r in rr if r['error_mm'] is not None])
