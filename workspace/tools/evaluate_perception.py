#!/usr/bin/env python3
"""Same held-out actual RGB-D samples for both methods; never train here."""
import argparse,json,time,os,sys
from pathlib import Path
import numpy as np,cv2
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src/perception_stage2'))
from perception_stage2.core import process,CLASSES,YoloDetector
p=argparse.ArgumentParser();p.add_argument('--dataset',type=Path,default=ROOT/'datasets/perception_stage2');p.add_argument('--method',choices=['baseline','yolo11'],default='baseline');p.add_argument('--weights',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
detector=None
if a.method=='yolo11':
 os.environ.setdefault('YOLO_CONFIG_DIR',str(ROOT/'log/perception_stage2/yolo_config'))
 import torch
 torch.set_num_threads(4);detector=YoloDetector(str(a.weights))
rows=[];records=json.loads((a.dataset/'records.json').read_text())
for record in records:
 if record['split']!='test':continue
 d=np.load(record['capture']);preview=d['rgb'].copy()
 for cls in CLASSES:
  r=process(d['rgb'],d['depth'],d['k'],d['transform'],cls,**({} if detector is None else {'detector':detector}))
  truth=next(x for x in record['annotations'] if x['class']==cls);r.update(sample=record['name'],arrangement=record['arrangement'],method=a.method)
  gtbox=truth['bbox_xyxy']
  def iou(b):
   x,y,w,h=b;inter=max(0,min(x+w,gtbox[2])-max(x,gtbox[0]))*max(0,min(y+h,gtbox[3])-max(y,gtbox[1]));return inter/max(w*h+(gtbox[2]-gtbox[0])*(gtbox[3]-gtbox[1])-inter,1e-8)
  r['best_detection_iou']=max([iou(c['bbox']) for c in r.get('detections',[])]+[0.]);r['correct_target_selection']=r['best_detection_iou']>=.5 and len(r.get('detections',[]))==1
  if r['success']:
   gt=np.array(truth['ground_truth_world'])-record['spawn'];r['position_error_m']=float(np.linalg.norm(np.array(r['position'])-gt))
   x,y,w,h=r['bbox'];cv2.rectangle(preview,(x,y),(x+w,y+h),(0,255,255),1);cv2.putText(preview,cls,(x,max(12,y-5)),0,.35,(0,255,255),1)
   if r['orientation_valid']:
    q=r['orientation'];yaw=2*np.arctan2(q[2],q[3]);gtq=truth['ground_truth_orientation'];gtyaw=np.arctan2(2*(gtq.get('w',1)*gtq.get('z',0)+gtq.get('x',0)*gtq.get('y',0)),1-2*(gtq.get('y',0)**2+gtq.get('z',0)**2));period=r['yaw_symmetry_period_rad'];r['yaw_error_mod_symmetry_rad']=float(abs((yaw-gtyaw+period/2)%period-period/2))
  rows.append(r)
 cv2.imwrite(str(a.output/(record['name']+'.png')),preview)
summary={'method':a.method,'requests':len(rows),'valid_outputs':sum(x['success'] for x in rows),'held_out_arrangements':sorted(set(x['arrangement'] for x in rows)),'per_class':{}}
for cls in CLASSES:
 rr=[x for x in rows if x['requested_class']==cls];errors=[x['position_error_m'] for x in rr if x['success']];yaw=[x['yaw_error_mod_symmetry_rad'] for x in rr if 'yaw_error_mod_symmetry_rad' in x]
 summary['per_class'][cls]={'requests':len(rr),'correct_target_selections':sum(x['correct_target_selection'] for x in rr),'detection_failures':sum(not x.get('detections') for x in rr),'incorrect_or_ambiguous_selections':sum(bool(x.get('detections')) and not x['correct_target_selection'] for x in rr),'valid_outputs':len(errors),'selection_and_localization_within_5cm':sum(e<.05 for e in errors),'mean_position_error_m':float(np.mean(errors)) if errors else None,'max_position_error_m':max(errors) if errors else None,'mean_latency_ms':float(np.mean([x['latency_ms'] for x in rr])) if rr else None,'mean_yaw_error_mod90_rad':float(np.mean(yaw)) if yaw else None,'failure_statuses':{s:sum(x['status']==s for x in rr) for s in set(x['status'] for x in rr)}}
(a.output/'results.json').write_text(json.dumps(rows,indent=2));(a.output/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
