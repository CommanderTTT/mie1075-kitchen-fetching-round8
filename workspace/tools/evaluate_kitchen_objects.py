#!/usr/bin/env python3
"""Paired frozen new-object test. Truth is used only after inference."""
import os,json,hashlib,time,sys,collections
from pathlib import Path
import numpy as np,cv2
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_AUTOINSTALL']='false';os.environ['YOLO_CONFIG_DIR']=str(R/'log/kitchen_objects_quintic_20261027/ml/yolo_config')
from perception_stage2.core import process,YoloDetector
D=R/'docs/verification/kitchen_objects_quintic_20261027';data=R/'datasets/kitchen_objects_v2';freeze=json.load(open(D/'training_result.json'));weights=Path(freeze['best_weights']);assert hashlib.sha256(weights.read_bytes()).hexdigest()==freeze['best_sha256'];det=YoloDetector(str(weights));records=[r for r in json.load(open(data/'records.json')) if r['split']=='test'];assert records and all(r['arrangement']>=340 for r in records);rows=[]
def iou(b,g):
 x,y,w,h=b;u,v,X,Y=g;inter=max(0,min(x+w,X)-max(x,u))*max(0,min(y+h,Y)-max(y,v));return inter/max(1,w*h+(X-u)*(Y-v)-inter)
for index,record in enumerate(records):
 d=np.load(record['capture']);assert hashlib.sha256(Path(record['capture']).read_bytes()).hexdigest()==record['capture_sha256']
 for cls in ['mustard_bottle','salt_jar']:
  for method in (['baseline','yolo11'] if index%2 else ['yolo11','baseline']):
   result=process(d['rgb'],d['depth'],d['k'],d['transform'],cls,**({'detector':det} if method=='yolo11' else {}));truth=[a for a in record['annotations'] if a['class']==cls];pred=result.get('detections',[]);pairs=sorted([(iou(p['bbox'],a['bbox_xyxy']),i,j) for i,p in enumerate(pred) for j,a in enumerate(truth)],reverse=True);usedp=set();usedt=set()
   for score,i,j in pairs:
    if score>=.5 and i not in usedp and j not in usedt:usedp.add(i);usedt.add(j)
   selected=max(truth,key=lambda a:iou(result['bbox'],a['bbox_xyxy'])) if result['success'] and truth else None;correct=bool(selected and iou(result['bbox'],selected['bbox_xyxy'])>=.5);error=float(np.linalg.norm(np.array(result['position'])-selected['position_base'])*1000) if correct else None
   row={'sample':record['name'],'group':record['arrangement'],'method':method,'class':cls,'visible_instances':len(truth),'tp':len(usedp),'fp':len(pred)-len(usedp),'fn':len(truth)-len(usedt),'success':result['success'],'correct_selection':correct,'position_error_mm':error,'status':result['status'],'latency_ms':result['latency_ms'],'confidence':result['confidence'],'rejections':result.get('rejections',[]),'ambiguous_expected_rejection':len(truth)>1,'result':result};rows.append(row)
   if record['name'].endswith('view_02'):
    im=d['rgb'].copy()
    for a in truth:
     x,y,X,Y=map(int,a['bbox_xyxy']);cv2.rectangle(im,(x,y),(X,Y),(0,255,255),1)
    for p in pred:
     x,y,w,h=p['bbox'];cv2.rectangle(im,(x,y),(x+w,y+h),(0,0,255),1)
    cv2.putText(im,cls+' '+method+' '+result['status'],(5,20),0,.45,(255,255,255),1);cv2.imwrite(str(D/(record['name']+'_'+cls+'_'+method+'.png')),im)
summary=[]
for method in ['baseline','yolo11']:
 for cls in ['mustard_bottle','salt_jar']:
  r=[v for v in rows if v['method']==method and v['class']==cls];single=[v for v in r if v['visible_instances']==1];err=[v['position_error_mm'] for v in single if v['position_error_mm'] is not None];tp=sum(v['tp'] for v in r);fp=sum(v['fp'] for v in r);fn=sum(v['fn'] for v in r)
  summary.append({'method':method,'class':cls,'requests':len(r),'tp':tp,'fp':fp,'fn':fn,'precision':tp/(tp+fp) if tp+fp else None,'recall':tp/(tp+fn) if tp+fn else None,'single_visible_requests':len(single),'correct_valid_single':sum(v['correct_selection'] for v in single),'correct_valid_single_confidence_ge065':sum(v['correct_selection'] and v['confidence']>=.65 for v in single),'correct_within10mm':sum(v['correct_selection'] and v['position_error_mm']<10 for v in single),'mean_error_mm_valid_single':float(np.mean(err)) if err else None,'median_error_mm_valid_single':float(np.median(err)) if err else None,'absent_requests':sum(v['visible_instances']==0 for v in r),'absent_false_valid':sum(v['visible_instances']==0 and v['success'] for v in r),'ambiguous_requests':sum(v['visible_instances']>1 for v in r),'ambiguous_false_valid':sum(v['visible_instances']>1 and v['success'] for v in r),'median_latency_ms':float(np.median([v['latency_ms'] for v in r])),'status_counts':dict(collections.Counter(v['status'] for v in r))})
(D/'perception_test_requests.json').write_text(json.dumps(rows,indent=2)+'\n');(D/'perception_test_summary.json').write_text(json.dumps({'images':len(records),'arrangements':sorted({r['arrangement'] for r in records}),'frozen_weight_sha256':freeze['best_sha256'],'methods':summary,'no_runtime_truth':True,'orientation':'upright support prior; yaw not observed; not a 6D pose accuracy claim'},indent=2)+'\n');print(json.dumps(summary,indent=2))
