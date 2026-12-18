#!/usr/bin/env python3
"""CPU-capable isolated YOLO11 fine tuning; no held-out images used for selection."""
import os,json,hashlib,time,random
from pathlib import Path
R=Path(__file__).resolve().parents[1];os.environ['YOLO_AUTOINSTALL']='false';os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config')
for key,folder in [('MPLCONFIGDIR','matplotlib'),('TORCH_HOME','torch'),('XDG_CACHE_HOME','ml_cache'),('TMPDIR','ml_tmp')]:
 path=R/'log/stage4/taskview_yolo_20261026'/folder;path.mkdir(parents=True,exist_ok=True);os.environ[key]=str(path)
import torch,numpy as np,ultralytics
from ultralytics import YOLO
out=R/'docs/verification/stage4/taskview_yolo_20261026';data=R/'datasets/stage4_taskview_v1';assert not (R/'runs/stage4_taskview_v1').exists(),'Do not overwrite an existing training run';torch.set_num_threads(8);random.seed(107526);np.random.seed(107526);torch.manual_seed(107526)
records=json.loads((data/'records.json').read_text());assert not any(r['split']=='test' for r in records),'Freeze model before opening new test captures';assert all(r['arrangement'] not in [7,8,9,12,13] for r in records if r['split']=='train')
source=R/'runs/perception_stage2/yolo11n/weights/best.pt';before={'initial_weights_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'initial_model':str(source.relative_to(R)),'training_data_summary':json.loads((data/'summary.json').read_text()),'records_sha256_before_test_collection':hashlib.sha256((data/'records.json').read_bytes()).hexdigest(),'torch':torch.__version__,'ultralytics':ultralytics.__version__,'cuda_available':torch.cuda.is_available(),'training_device':'cpu','threads':8,'seed':107526,'max_training_hours':.5,'epochs_requested':45,'threshold_unchanged':.25,'legacy_test_not_used':True};(out/'training_preflight.json').write_text(json.dumps(before,indent=2)+'\n');start=time.monotonic();model=YOLO(source)
result=model.train(data=str(data/'data.yaml'),epochs=45,time=.5,imgsz=640,batch=8,device='cpu',workers=0,seed=107526,deterministic=True,project=str(R/'runs'),name='stage4_taskview_v1',exist_ok=False,plots=True,amp=False,patience=12,cache=False,optimizer='AdamW',lr0=.002,degrees=12.,translate=.08,scale=.35,fliplr=.5,flipud=0.,mosaic=.5,close_mosaic=8)
best=Path(result.save_dir)/'weights/best.pt';report={**before,'training_wall_seconds':time.monotonic()-start,'save_dir':str(result.save_dir),'best_weights':str(best),'best_sha256':hashlib.sha256(best.read_bytes()).hexdigest(),'metrics':result.results_dict,'freeze_time_utc':__import__('datetime').datetime.now(__import__('datetime').timezone.utc).isoformat(),'test_data_collected_at_freeze':False};(out/'training_result.json').write_text(json.dumps(report,indent=2,default=str)+'\n');print(json.dumps(report,indent=2,default=str))
