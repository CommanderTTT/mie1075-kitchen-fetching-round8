#!/usr/bin/env python3
"""Paired ROI experiments. Inference receives only image/depth/K/TF/class."""
import argparse,json,sys,os,time,hashlib
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config');os.environ['YOLO_AUTOINSTALL']='false'
from perception_stage2.core import process,YoloDetector,CLASSES
from perception_stage2.roi import RefinedDetector,observable_localize
p=argparse.ArgumentParser();p.add_argument('--records',default='datasets/stage4_taskview_v1/records.json');p.add_argument('--split',default='val');p.add_argument('--output',required=True);a=p.parse_args();out=R/a.output;assert out.is_relative_to(R) and not out.exists();out.mkdir(parents=True)
model=YoloDetector(str(R/'runs/stage4_taskview_v1/weights/best.pt'));methods={'baseline':None,'current_yolo':model,'depth_roi':RefinedDetector(model,'depth'),'color_roi':RefinedDetector(model,'color')};records=[r for r in json.loads((R/a.records).read_text()) if r['split']==a.split];rows=[]
def iou(b,g):
 x,y,w,h=b;u,v,s,t=g;area=max(0,min(x+w,s)-max(x,u))*max(0,min(y+h,t)-max(y,v));return area/max(1e-9,w*h+(s-u)*(t-v)-area)
for record in records:
 d=np.load(record['capture'])
 for method,det in methods.items():
  if isinstance(det,RefinedDetector):det.depth=d['depth']
  for cls in CLASSES:
   result=process(d['rgb'],d['depth'],d['k'],d['transform'],cls,**(({'detector':det,'localizer':observable_localize} if isinstance(det,RefinedDetector) else {'detector':det}) if det else {}));gt=next((g for g in record['annotations'] if g['class']==cls),None);pred=result.get('detections',[]);tp=int(gt is not None and max([iou(c['bbox'],gt['bbox_xyxy']) for c in pred],default=0)>=.5);err=float(np.linalg.norm(np.array(result['position'])-gt['position_base'])*1000) if result['success'] and gt else None
   rows.append({'sample':record['name'],'class':cls,'method':method,'visible':gt is not None,'tp':tp,'fp':len(pred)-tp,'fn':int(gt is not None)-tp,'correct':bool(result['success'] and gt and iou(result['bbox'],gt['bbox_xyxy'])>=.5),'accurate_20mm':bool(result['success'] and gt and iou(result['bbox'],gt['bbox_xyxy'])>=.5 and err<20),'error_mm':err,'result':result})
 (out/'requests.json').write_text(json.dumps(rows,indent=2)+'\n')
summary=[]
for method in methods:
 for cls in CLASSES:
  rr=[r for r in rows if r['method']==method and r['class']==cls];pos=[r for r in rr if r['visible']];ok=[r for r in pos if r['correct']];tp=sum(r['tp'] for r in rr);fp=sum(r['fp'] for r in rr);fn=sum(r['fn'] for r in rr);summary.append({'method':method,'class':cls,'visible':len(pos),'correct_3d':len(ok),'accurate_20mm':sum(r['accurate_20mm'] for r in pos),'gate_065':sum(r['correct'] and r['result']['confidence']>=.65 for r in pos),'precision':tp/(tp+fp) if tp+fp else None,'recall':tp/(tp+fn) if tp+fn else None,'mean_error_mm':float(np.mean([r['error_mm'] for r in ok])) if ok else None,'max_error_mm':max([r['error_mm'] for r in ok],default=None),'median_pipeline_ms':float(np.median([r['result']['latency_ms'] for r in rr[1:]])),'false_localization_absent':sum(r['result']['success'] and not r['visible'] for r in rr),'status_counts':{s:sum(r['result']['status']==s for r in rr) for s in {r['result']['status'] for r in rr}}})
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
