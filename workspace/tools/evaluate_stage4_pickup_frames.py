#!/usr/bin/env python3
"""Paired methods on NEW Stage4 wrist frames before first contact. Truth eval only."""
import argparse,os,json,sys,time,math,hashlib
from pathlib import Path
import numpy as np,cv2
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src/perception_stage2'));from perception_stage2.core import process,YoloDetector
from stage3_evidence_time import align_packets
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--method',choices=['baseline','yolo11'],required=True);p.add_argument('--weights',type=Path,default=ROOT/'runs/perception_stage2/yolo11n/weights/best.pt');p.add_argument('--rotation',type=int,choices=[0,90,180,270],default=0);a=p.parse_args();s=a.session.resolve();out=a.output.resolve();assert s.is_relative_to(ROOT) and out.is_relative_to(ROOT);out.mkdir(parents=True,exist_ok=True)
os.environ.setdefault('YOLO_CONFIG_DIR',str(ROOT/'log/stage4/yolo_config'))
detector=None
if a.method=='yolo11':
 import torch
 torch.set_num_threads(4);detector=YoloDetector(str(a.weights.resolve()))
 if a.rotation:
  raw_detector=detector
  def rotated_detector(image,requested):
   candidates=raw_detector(np.ascontiguousarray(np.rot90(image,a.rotation//90)),requested);out=[]
   for c in candidates:
    c['mask']=np.ascontiguousarray(np.rot90(c['mask'],-a.rotation//90));yy,xx=np.nonzero(c['mask']);c['bbox']=[int(xx.min()),int(yy.min()),int(np.ptp(xx)+1),int(np.ptp(yy)+1)];out.append(c)
   return out
  detector=rotated_detector
clock=np.array(json.load(open(s/'clock.json')));feedback=json.load(open(s/'feedback.json'));poses=align_packets(json.load(open(s/'poses_ground_truth.json')),clock);pose_times=np.array([x['wall'] for x in poses]);closing=min([x['wall'] for x in feedback if x['msg']['current_step']=='CLOSE']+[clock[-1,0]])
# At most 3 evenly spaced frames per image-based acquisition/approach stage.
# Selection uses only timestamps/task phase, never truth or detector success.
frames=[];skipped=[]
for f in sorted((s/'frames').glob('*.json')):
 try:d=json.load(open(f));stamp=d['rgb_stamp'][0]+d['rgb_stamp'][1]*1e-9
 except (ValueError,KeyError,OSError) as e:skipped.append({'file':str(f.relative_to(ROOT)),'error':type(e).__name__,'size':f.stat().st_size});continue
 wall=float(np.interp(stamp,clock[:,1],clock[:,0]));past=[x for x in feedback if x['wall']<=wall];step=past[-1]['msg']['current_step'] if past else 'STARTUP'
 if wall>=closing or step not in ['REACH_PICKUP','APPROACH','GRASP','SEED']:continue
 frames.append((f,stamp,wall,step))
selected=[]
for step in sorted({x[3] for x in frames}):
 rr=[x for x in frames if x[3]==step];selected.extend(rr[i] for i in sorted(set(np.linspace(0,len(rr)-1,min(3,len(rr))).astype(int))))
rows=[]
for f,stamp,wall,step in sorted(selected):
 d=np.load(f.with_suffix('.npz'));kwargs={} if detector is None else {'detector':detector};result=process(d['rgb'],d['depth'],d['k'],d['transform'],'yellow_cylinder',**kwargs)
 packet=poses[int(np.argmin(abs(pose_times-wall)))];robot=next(x for x in packet['data'] if x['name']=='mobile_manipulator');obj=next(x for x in packet['data'] if x['name']=='workpiece');q=robot['orientation'];R=Rotation.from_quat([q.get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]).as_matrix();t=np.array([robot['position'][k] for k in 'xyz']);truth=R.T@(np.array([obj['position'][k] for k in 'xyz'])-t)
 result.update(frame=str(f.relative_to(ROOT)),frame_sha256=hashlib.sha256(f.with_suffix('.npz').read_bytes()).hexdigest(),method=a.method,diagnostic_rotation_deg=a.rotation,sim=stamp,step=step,truth_position_base_evaluation_only=truth.tolist(),truth_sample_wall_delta_s=abs(packet['wall']-wall))
 if result['success']:result['position_error_m']=float(np.linalg.norm(np.array(result['position'])-truth))
 rows.append(result);preview=d['rgb'].copy()
 if result.get('bbox'):
  x,y,w,h=result['bbox'];cv2.rectangle(preview,(x,y),(x+w,y+h),(0,255,255),2)
 cv2.putText(preview,step+' '+result['status'],(5,20),0,.45,(0,255,255),1);cv2.imwrite(str(out/(f.stem+'.png')),preview)
(out/'results.json').write_text(json.dumps(rows,indent=2)+'\n');(out/'summary.json').write_text(json.dumps({'method':a.method,'session':str(s),'skipped_invalid_metadata':skipped,'frames':len(rows),'valid':sum(r['success'] for r in rows),'valid_with_confidence_ge_065':sum(r['success'] and r.get('confidence',0)>=.65 for r in rows),'diagnostic_rotation_deg':a.rotation,'rotation_scope':'post-hoc orientation ablation only; NOT deployed or an independent held-out result','position_error_mean_mm_on_valid':float(np.mean([r['position_error_m']*1000 for r in rows if r['success']])) if any(r['success'] for r in rows) else None,'selection':'up to3 uniform frames per acquisition/approach stage, before closure; not conditioned on success','scope':'single new mission, correlated moving-camera frames; known upright target; no training overlap by capture hash; truth used only after inference'},indent=2)+'\n')
print('samples',len(rows),'valid',sum(r['success'] for r in rows))
