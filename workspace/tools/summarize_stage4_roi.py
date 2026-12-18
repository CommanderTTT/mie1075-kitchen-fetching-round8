#!/usr/bin/env python3
"""Report paired frozen-test metrics and previews without changing inference."""
import json,csv,hashlib,sys,os
from pathlib import Path
import cv2,numpy as np
os.environ.setdefault('MPLCONFIGDIR',str(Path(__file__).resolve().parents[1]/'log/stage4/matplotlib'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/roi_geometry_20261026';rows=json.loads((out/'independent_test/requests.json').read_text());summary=json.loads((out/'independent_test/summary.json').read_text());records=json.loads((R/'datasets/stage4_roi_v1/records.json').read_text());old=json.loads((R/'datasets/stage4_taskview_v1/records.json').read_text());hashes={r['image_sha256'] for r in old};assert not any(r['image_sha256'] in hashes for r in records)
(out/'dataset_independence.json').write_text(json.dumps({'new_images':len(records),'new_groups':sorted({r['arrangement'] for r in records}),'new_visible_by_class':{c:sum(a['class']==c for r in records for a in r['annotations']) for c in ['yellow_cylinder','blue_box','green_cylinder']},'exact_rgb_overlap_with_all_previous_splits':0,'old_split_records_sha256':hashlib.sha256((R/'datasets/stage4_taskview_v1/records.json').read_bytes()).hexdigest(),'all_rgb_depth_stamps_equal':all(json.loads(Path(r['frame_meta']).read_text())['rgb_stamp']==json.loads(Path(r['frame_meta']).read_text())['depth_stamp'] for r in records),'shared_camera_posture_categories':True,'independent_units':'4 layouts, not32 independent experiments','quality':[{'sample':r['name'],'quality':r['quality']} for r in records]},indent=2)+'\n')
paired={}
for cls in ['yellow_cylinder','blue_box','green_cylinder']:
 groups={m:{r['sample']:r for r in rows if r['method']==m and r['class']==cls and r['accurate_20mm']} for m in ['baseline','current_yolo','color_roi','depth_roi']};common=set.intersection(*(set(g) for g in groups.values()));paired[cls]={'common_accurate_samples':sorted(common),'mean_error_mm':{m:float(np.mean([g[n]['error_mm'] for n in common])) if common else None for m,g in groups.items()}}
(out/'paired_errors.json').write_text(json.dumps(paired,indent=2)+'\n')
with (out/'summary.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=list(summary[0]),lineterminator='\n');w.writeheader();w.writerows(summary)
methods=['baseline','current_yolo','depth_roi','color_roi'];ys=[next(r for r in summary if r['method']==m and r['class']=='yellow_cylinder') for m in methods];fig,axes=plt.subplots(1,2,figsize=(11,4));axes[0].bar(methods,[r['accurate_20mm'] for r in ys]);axes[0].set_ylim(0,24);axes[0].set_ylabel('Correct selection and error <20mm /24 visible');axes[1].bar(methods,[r['mean_error_mm'] for r in ys]);axes[1].set_ylabel('Mean error mm, each method accepted subset');fig.suptitle('Frozen new arrangements400-403; 32 real wrist RGB-D frames');fig.tight_layout();fig.savefig(out/'new_test_comparison.png',dpi=150);plt.close(fig)
for record in records:
 if not record['name'].endswith('view_00'):continue
 d=np.load(record['capture']);panels=[]
 for method in methods:
  img=d['rgb'].copy()
  for gt in record['annotations']:
   u,v,s,t=map(int,gt['bbox_xyxy']);cv2.rectangle(img,(u,v),(s,t),(255,255,0),1)
  rr=[r for r in rows if r['sample']==record['name'] and r['method']==method]
  for r in rr:
   for c in r['result'].get('detections',[]):
    x,y,w,h=c['bbox'];cv2.rectangle(img,(x,y),(x+w,y+h),(0,0,255),1)
  cv2.putText(img,method+'; cyan label/red candidate',(4,20),0,.45,(255,255,255),1);panels.append(cv2.resize(img,(480,360)))
 cv2.imwrite(str(out/(record['name']+'_paired.png')),np.vstack((np.hstack(panels[:2]),np.hstack(panels[2:]))))
print(json.dumps(paired,indent=2))
