#!/usr/bin/env python3
"""Warm paired CPU latency; frozen outputs must match accuracy pass."""
import os,sys,json,time
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config');os.environ['YOLO_AUTOINSTALL']='false'
from perception_stage2.core import process,color_candidates,YoloDetector
from perception_stage2.roi import RefinedDetector
from perception_stage2.active_geometry import class_localize
from perception_stage2.bounded_box import improved_localize
import torch
out=R/'docs/verification/stage4/blue_final_20261026';records=json.load(open(R/'datasets/stage4_blue_final_all_attempts/records.json'));model=YoloDetector(str(R/'runs/stage4_taskview_v1/weights/best.pt'));refined=RefinedDetector(model,'color');methods={'baseline':(color_candidates,None),'yolo11':(model,None),'class_yolo':(refined,class_localize),'improved_active':(refined,improved_localize)};expected={(r['sample'],r['class'],r['method']):r['result'] for r in json.load(open(out/'independent_all_attempts/requests.json'))}
def run(d,cls,method):
 from perception_stage2.core import localize
 detector,localizer=methods[method];geometry=[]
 def measured(*args):
  start=time.perf_counter()
  try:return (localizer or localize)(*args)
  finally:geometry.append((time.perf_counter()-start)*1000)
 result=process(d['rgb'],d['depth'],d['k'],d['transform'],cls,detector=detector,localizer=measured)
 return result,geometry
d=np.load(records[0]['capture'])
for method in methods:
 for cls in ['yellow_cylinder','blue_box']:run(d,cls,method)
rows=[]
for i,record in enumerate(records):
 d=np.load(record['capture']);order=list(methods);order=order[i%4:]+order[:i%4]
 for method in order:
  for cls in ['yellow_cylinder','blue_box']:
   r,geometry=run(d,cls,method);old=dict(expected[record['name'],cls,method]);elapsed=r.pop('latency_ms');old.pop('latency_ms');assert r==old,'Frozen inference changed';rows.append({'sample':record['name'],'method':method,'class':cls,'pipeline_ms':elapsed,'geometry_ms':sum(geometry),'status':r['status']})
summary=[]
for method in methods:
 for cls in ['yellow_cylinder','blue_box']:
  rr=[r['pipeline_ms'] for r in rows if r['method']==method and r['class']==cls];summary.append({'method':method,'class':cls,'requests':len(rr),'median_ms':float(np.median(rr)),'geometry_median_ms':float(np.median([r['geometry_ms'] for r in rows if r['method']==method and r['class']==cls])),'p95_ms':float(np.percentile(rr,95))})
(out/'isolated_latency.json').write_text(json.dumps({'scope':'after Gazebo stopped; one explicit warmup/class/method,3 matched test frames including1 runtime-stale observation for offline timing only,method order rotated; entire pipeline incl detection; raw accuracy cold timings retained separately','torch_cpu_threads':torch.get_num_threads(),'device':str(next(model.model.model.parameters()).device),'frozen_outputs_match':True,'summary':summary,'samples':rows},indent=2)+'\n');print(json.dumps(summary,indent=2))
