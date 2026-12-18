#!/usr/bin/env python3
"""Paired new-view evaluation; inference never receives labels or simulation poses."""
import argparse,json,sys,os,math,time
from pathlib import Path
import numpy as np,cv2
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config');os.environ['YOLO_AUTOINSTALL']='false'
from perception_stage2.core import process,YoloDetector,color_candidates
from perception_stage2.roi import RefinedDetector
from perception_stage2.active_geometry import class_localize,MultiViewFusion
from perception_stage2.bounded_box import improved_localize
p=argparse.ArgumentParser();p.add_argument('--records',required=True);p.add_argument('--output',required=True);a=p.parse_args();out=R/a.output;assert out.is_relative_to(R) and not out.exists();out.mkdir(parents=True);model=YoloDetector(str(R/'runs/stage4_taskview_v1/weights/best.pt'));refined=RefinedDetector(model,'color');methods={'baseline':(color_candidates,None),'yolo11':(model,None),'class_yolo':(refined,class_localize),'improved_active':(refined,improved_localize)};rows=[];records=json.load(open(R/a.records))
def iou(b,g):
 x,y,w,h=b;u,v,s,t=g;inter=max(0,min(x+w,s)-max(x,u))*max(0,min(y+h,t)-max(y,v));return inter/max(1e-9,w*h+(s-u)*(t-v)-inter)
for i,record in enumerate(records):
 d=np.load(record['capture']);ordered=list(methods);ordered=ordered[i%4:]+ordered[:i%4]
 for method in ordered:
  detector,localizer=methods[method];preview=d['rgb'].copy()
  for cls in ['yellow_cylinder','blue_box']:
   kwargs={'detector':detector}
   if localizer:kwargs['localizer']=localizer
   result=process(d['rgb'],d['depth'],d['k'],d['transform'],cls,**kwargs)
   # Labels are accessed AFTER result; no scene coordinates in inference.
   gt=next((g for g in record['annotations'] if g['class']==cls),None);pred=result.get('detections',[]);tp=int(gt is not None and max([iou(c['bbox'],gt['bbox_xyxy']) for c in pred],default=0)>=.5);correct=bool(gt and result['success'] and iou(result['bbox'],gt['bbox_xyxy'])>=.5);err=float(np.linalg.norm(np.array(result['position'])-gt['position_base'])*1000) if gt and result['success'] else None;angle=None
   if correct and result.get('orientation_valid'):
    r=Rotation.from_quat(result['orientation']);g=Rotation.from_quat(gt['orientation_base']);angle=min((r.inv()*g*Rotation.from_euler('z',k*math.pi/2)).magnitude() for k in range(4))*180/math.pi
   rows.append({'sample':record['name'],'group':record['arrangement'],'split':record['split'],'view':record['view'],'observation_sim':record['observation_sim'],'class':cls,'method':method,'visible':gt is not None,'tp':tp,'fp':len(pred)-tp,'fn':int(gt is not None)-tp,'correct_selection':correct,'accurate_20mm':bool(correct and err<20),'error_mm':err,'orientation_error_deg_mod90':angle,'result':result})
   if gt:cv2.rectangle(preview,tuple(gt['bbox_xyxy'][:2]),tuple(gt['bbox_xyxy'][2:]),(255,255,0),1)
   for c in pred:
    x,y,w,h=c['bbox'];cv2.rectangle(preview,(x,y),(x+w,y+h),(0,0,255),1)
  cv2.putText(preview,method+' cyan=label red=candidate',(5,20),0,.45,(255,255,255),1);cv2.imwrite(str(out/(record['name']+'_'+method+'.png')),preview)
 (out/'requests.json').write_text(json.dumps(rows,indent=2)+'\n')
summary=[]
for method in methods:
 for cls in ['yellow_cylinder','blue_box']:
  for scope in ['ALL','initial','supplementary']:
   rr=[r for r in rows if r['method']==method and r['class']==cls and (scope=='ALL' or (r['view']=='initial')==(scope=='initial'))];pos=[r for r in rr if r['visible']];ok=[r for r in pos if r['accurate_20mm']];tp=sum(r['tp'] for r in rr);fp=sum(r['fp'] for r in rr);fn=sum(r['fn'] for r in rr);angles=[r['orientation_error_deg_mod90'] for r in ok if r['orientation_error_deg_mod90'] is not None];summary.append({'method':method,'class':cls,'scope':scope,'requests':len(rr),'visible':len(pos),'tp':tp,'fp':fp,'fn':fn,'precision':tp/(tp+fp) if tp+fp else None,'recall':tp/(tp+fn) if tp+fn else None,'pipeline_valid':sum(r['result']['success'] for r in rr),'correct_selection':sum(r['correct_selection'] for r in rr),'accurate_20mm':len(ok),'confidence_ge065_accurate':sum(r['result']['confidence']>=.65 for r in ok),'mean_error_mm_on_accurate':float(np.mean([r['error_mm'] for r in ok])) if ok else None,'max_error_mm_on_accurate':max([r['error_mm'] for r in ok],default=None),'mean_orientation_error_deg_on_accurate':float(np.mean(angles)) if angles else None,'median_pipeline_ms':float(np.median([r['result']['latency_ms'] for r in rr])) if rr else None,'statuses':{s:sum(r['result']['status']==s for r in rr) for s in {r['result']['status'] for r in rr}}})
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps([r for r in summary if r['scope']=='ALL'],indent=2))
# Pairwise source-time-gated common-map fusion, never use ground truth for the fused output.
fused=[]
for group in sorted({r['arrangement'] for r in records}):
 for method in methods:
  for cls in ['yellow_cylinder','blue_box']:
   fusion=MultiViewFusion();rr=sorted([r for r in rows if r['group']==group and r['method']==method and r['class']==cls],key=lambda r:r['observation_sim'])
   for row in rr:
    record=next(r for r in records if r['name']==row['sample']);obs=dict(row['result']);tr=record['map_from_base_at_source']['transform'];rot=Rotation.from_quat([tr['rotation'][k] for k in ['x','y','z','w']]);t=np.array([tr['translation'][k] for k in 'xyz'])
    if obs['success']:obs['position']=(rot.apply(obs['position'])+t).tolist()
    result=fusion.add(obs,row['observation_sim'],'map',row['observation_sim'],row['view']);gt=next((g for g in record['annotations'] if g['class']==cls),None);err=float(np.linalg.norm(np.array(result['position'])-gt['position_map'])*1000) if result['success'] and gt else None;fused.append({'group':group,'method':method,'class':cls,'view':row['view'],'result':result,'error_mm':err})
(out/'fusion.json').write_text(json.dumps(fused,indent=2)+'\n')
