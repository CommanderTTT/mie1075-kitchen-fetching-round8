#!/usr/bin/env python3
"""Run only in isolated ML environment; weights/data remain ignored."""
import os,argparse,json,random,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
os.environ.setdefault('YOLO_CONFIG_DIR',str(ROOT/'log/perception_stage2/yolo_config'))
p=argparse.ArgumentParser();p.add_argument('--data',default=str(ROOT/'datasets/perception_stage2/data.yaml'));p.add_argument('--epochs',type=int,default=30);p.add_argument('--device',default='cpu');p.add_argument('--threads',type=int,default=4);a=p.parse_args()
import torch,ultralytics,numpy as np
from ultralytics import YOLO
torch.set_num_threads(a.threads);random.seed(1075);np.random.seed(1075);torch.manual_seed(1075)
weights=ROOT/'weights';weights.mkdir(exist_ok=True)
# Official upstream pretrained release; YOLO accepts the named checkpoint and downloads it.
os.chdir(weights);model=YOLO('yolo11n.pt')
r=model.train(data=a.data,epochs=a.epochs,imgsz=640,batch=4,device=a.device,workers=0,seed=1075,deterministic=True,project=str(ROOT/'runs/perception_stage2'),name='yolo11n',exist_ok=False,plots=True,amp=False,patience=30,cache=False,fliplr=0.,flipud=0.)
info={'torch':torch.__version__,'ultralytics':ultralytics.__version__,'cuda_available':torch.cuda.is_available(),'device':a.device,'seed':1075,'epochs_requested':a.epochs,'pretrained_sha256':hashlib.sha256((weights/'yolo11n.pt').read_bytes()).hexdigest(),'save_dir':str(r.save_dir),'metrics':r.results_dict}
(ROOT/'log/perception_stage2/training_result.json').write_text(json.dumps(info,indent=2,default=str));print(json.dumps(info,indent=2,default=str))
