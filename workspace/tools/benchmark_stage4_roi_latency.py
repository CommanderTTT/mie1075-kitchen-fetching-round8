#!/usr/bin/env python3
"""Saved-frame CPU latency after simulation shutdown; no new accuracy selection."""
import json,os,time,sys
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config');os.environ['YOLO_AUTOINSTALL']='false'
from perception_stage2.core import process,YoloDetector,color_candidates
from perception_stage2.roi import RefinedDetector,observable_localize
out=R/'docs/verification/stage4/roi_geometry_20261026';model=YoloDetector(str(R/'runs/stage4_taskview_v1/weights/best.pt'));models={'baseline':color_candidates,'current_yolo':model,'depth_roi':RefinedDetector(model,'depth'),'color_roi':RefinedDetector(model,'color')};records=json.load(open(R/'datasets/stage4_roi_v1/records.json'));original={(r['sample'],r['method']):r['result'] for r in json.load(open(out/'independent_test/requests.json')) if r['class']=='yellow_cylinder'};rows=[];match=True
for i,row in enumerate(records):
 d=np.load(row['capture']);names=list(models);names=names[i%4:]+names[:i%4]
 for name in names:
  if isinstance(models[name],RefinedDetector):models[name].depth=d['depth']
  start=time.perf_counter();pred=models[name](d['rgb'],'yellow_cylinder');detect=(time.perf_counter()-start)*1000;r=process(d['rgb'],d['depth'],d['k'],d['transform'],'yellow_cylinder',**({} if name=='baseline' else ({'detector':models[name],'localizer':observable_localize} if isinstance(models[name],RefinedDetector) else {'detector':models[name]})));old=original[row['name'],name];match=match and r['status']==old['status'] and r['detections']==old['detections'];rows.append({'sample':row['name'],'method':name,'detector_only_ms':detect,'full_pipeline_ms':r['latency_ms'],'first_method_sample':i==0})
summary=[]
for name in models:
 rr=[r for r in rows if r['method']==name];summary.append({'method':name,'yellow_requests':len(rr),'detector_median_ms':float(np.median([r['detector_only_ms'] for r in rr])),'detector_p95_ms':float(np.percentile([r['detector_only_ms'] for r in rr],95)),'pipeline_median_ms':float(np.median([r['full_pipeline_ms'] for r in rr])),'pipeline_p95_ms':float(np.percentile([r['full_pipeline_ms'] for r in rr],95)),'first_detector_ms':rr[0]['detector_only_ms']})
assert match,'Frozen outputs changed; investigate reproducibility';(out/'isolated_latency.json').write_text(json.dumps({'scope':'CPU backend8 threads (wrapper requests4; backend resets8), OpenCV1, 32 same saved new independent test frames, yellow request, method order rotated, no Gazebo or training concurrent. Detector timing includes candidates/mask construction; pipeline separately reruns original process. First cold detector sample retained; no model/threshold tuning.','outputs_match_first_accuracy_pass':match,'summary':summary,'samples':rows},indent=2)+'\n');print(json.dumps(summary,indent=2))
