#!/usr/bin/env python3
"""Exploratory paired detectors, one fixed pre-grasp/failure frame per completed valid trial.
Only after physical runs; no inference output used to select a frame or robot command.
"""
import os,json,sys,hashlib,time
from pathlib import Path
import numpy as np,cv2
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'tools'));sys.path.insert(0,str(R/'src/perception_stage2'));os.environ['YOLO_CONFIG_DIR']=str(R/'log/stage4/yolo_config');os.environ['YOLO_AUTOINSTALL']='false'
from stage3_evidence_time import source_sim
from stage4_visible_surface import render_depth
from perception_stage2.core import process,YoloDetector
import argparse
parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=R/'docs/verification/stage4/expanded_20261026/perception');args=parser.parse_args();out=args.output.resolve();assert out.is_relative_to(R);assert not out.exists(),'Use a new --output directory; preserve prior evidence';out.mkdir(parents=True);
model=YoloDetector(str(R/'runs/stage4_taskview_v1/weights/best.pt'));results=[];skipped=[];selected_hashes=[]
def rot(q):return Rotation.from_quat([q.get(k,1 if k=='w' else 0) for k in ['x','y','z','w']]).as_matrix()
def iou(b,g):
 x,y,w,h=b;u,v,s,t=g;inter=max(0,min(x+w,s)-max(x,u))*max(0,min(y+h,t)-max(y,v));return inter/max(1e-9,w*h+(s-u)*(t-v)-inter)
for item in json.load(open(R/'docs/verification/stage4/expanded_20261026/trial_ledger_v2.json')):
 if item['classification']=='running' or item.get('infrastructure_fault'):continue
 s=Path(item['session']);fb=json.load(open(s/'feedback.json'));clock=np.array(json.load(open(s/'clock.json')));grasp=next((r for r in fb if r['msg']['current_step']=='GRASP'),None);outcome=json.load(open(s/'outcome.json'));boundary=float(np.interp(grasp['wall'],clock[:,0],clock[:,1])) if grasp else outcome.get('finished_sim');choices=[]
 for f in (s/'frames').glob('*.json'):
  m=json.load(open(f));stamp=m.get('observation_stamp',{});t=stamp.get('sec',0)+stamp.get('nanosec',0)*1e-9
  if boundary is not None and 0<=boundary-t<=1.:choices.append((t,f,m))
 if not choices:skipped.append({'trial':item['trial_id'],'reason':'no frame within1sim second before firstGRASP or failed action end'});continue
 t,f,meta=max(choices,key=lambda x:x[0]);assert meta['frame_id']=='base_link';assert meta['rgb_stamp']==meta['depth_stamp'];d=np.load(f.with_suffix('.npz'));selected_hashes.append({'trial':item['trial_id'],'rgb_pixel_sha256':hashlib.sha256(d['rgb'].tobytes()).hexdigest()});poses=json.load(open(s/'poses_ground_truth.json'));packet=min(poses,key=lambda p:abs((source_sim(p) or -999)-t));delta=(source_sim(packet) or -999)-t
 if abs(delta)>.05:skipped.append({'trial':item['trial_id'],'reason':'GT source time mismatch','delta':delta});continue
 entities={p['name']:p for p in packet['data']};robot=entities['mobile_manipulator'];target=entities['workpiece'];rb=rot(robot['orientation']);tb=np.array([robot['position'].get(k,0) for k in 'xyz']);ro=rot(target['orientation']);to=np.array([target['position'].get(k,0) for k in 'xyz']);rc=rb@d['transform'][:3,:3];tc=tb+rb@d['transform'][:3,3];h,w=d['depth'].shape;yy,xx=np.indices((h,w));k=d['k'];rays=np.column_stack(((xx.ravel()-k[2])/k[0],(yy.ravel()-k[5])/k[4],np.ones(h*w)));expected=render_depth(rays@rc.T@ro,(tc-to)@ro,'yellow_cylinder',[.03,.4]).reshape(h,w);projected=np.isfinite(expected);visible=projected&np.isfinite(d['depth'])&(abs(expected-d['depth'])<.008);v,u=np.nonzero(visible);fraction=float(len(u)/max(1,projected.sum()));gt=[int(u.min()),int(v.min()),int(u.max()+1),int(v.max()+1)] if len(u)>=40 and fraction>=.05 and np.ptp(u)>=3 and np.ptp(v)>=3 else None;gtcenter=rb.T@(to-tb)
 for method in ['baseline','yolo11_finetuned']:
  start=time.perf_counter();result=process(d['rgb'],d['depth'],k,d['transform'],'yellow_cylinder',**({'detector':model} if method!='baseline' else {}));preds=result.get('detections',[]);tp=int(gt is not None and max([iou(c['bbox'],gt) for c in preds],default=0)>=.5);correct=bool(gt and result['success'] and iou(result['bbox'],gt)>=.5);err=float(np.linalg.norm(np.array(result['position'])-gtcenter)*1000) if result['success'] and gt else None;matched=correct;correct=bool(matched and err is not None and err<20.);row={'trial':item['trial_id'],'method':method,'capture':str(f),'source_sim':t,'boundary_sim':boundary,'selection_delta_sim':boundary-t,'truth_delta_sim':delta,'visibility_pixels':len(u),'visible_fraction_in_frame':fraction,'gt_bbox':gt,'gt_center_base_link':gtcenter.tolist(),'tp':tp,'fp':len(preds)-tp,'fn':int(gt is not None)-tp,'correct_target_and_geometry_valid':matched,'correct_selection_and_valid_3d':correct,'base_link_error_mm':err,'raw_result':result};results.append(row)
  image=d['rgb'].copy()
  if gt:cv2.rectangle(image,tuple(gt[:2]),tuple(gt[2:]),(255,255,0),1)
  for c in preds:
   x,y,bw,bh=c['bbox'];cv2.rectangle(image,(x,y),(x+bw,y+bh),(0,0,255),1)
  cv2.imwrite(str(out/(item['scenario_id']+'_'+method+'.png')),image)
 (out/'requests.json').write_text(json.dumps(results,indent=2)+'\n')
summary=[]
for method in ['baseline','yolo11_finetuned']:
 rr=[r for r in results if r['method']==method];pos=[r for r in rr if r['gt_bbox'] is not None];tp=sum(r['tp'] for r in pos);fp=sum(r['fp'] for r in pos);fn=sum(r['fn'] for r in pos);ok=[r for r in pos if r['correct_selection_and_valid_3d']];summary.append({'method':method,'frames':len(rr),'adequately_visible':len(pos),'precision':tp/(tp+fp) if tp+fp else None,'recall':tp/(tp+fn) if tp+fn else None,'correct_valid3d':len(ok),'gate065_correct':sum(r['raw_result']['confidence']>=.65 for r in ok),'mean_error_mm_valid':float(np.mean([r['base_link_error_mm'] for r in ok])) if ok else None,'median_pipeline_ms_including_cold':float(np.median([r['raw_result']['latency_ms'] for r in rr])) if rr else None,'rejections':dict(__import__('collections').Counter(r['raw_result']['status'] for r in rr))})
(out/'summary.json').write_text(json.dumps({'summary':summary,'skipped':skipped,'selection':'exploratory posthoc fixed phase rule, one frame per mission before firstGRASP or failed-action end; no model-based cherry picking','labels':'analytic CAD visible-depth agreement8mm, >=40px and5% projection, GT evaluation only','error_frame':'actual robot base_link; excludes AMCL map error, compare separately from accepted target map errors','no_training':True,'localization_correctness':'matched bboxIoU>=.5 and base_link center error<20mm; geometryOK and confidence gate reported separately','detection_denominator':'adequately visible positive frames only; insufficient geometry is not an absent-target negative; no specificity claim','weight_sha256':hashlib.sha256((R/'runs/stage4_taskview_v1/weights/best.pt').read_bytes()).hexdigest()},indent=2)+'\n');print(json.dumps(summary,indent=2))

training_hashes={}
for p in (R/'datasets/stage4_taskview_v1/images/train').glob('*'):
 image=cv2.imread(str(p))
 if image is not None:training_hashes.setdefault(hashlib.sha256(image.tobytes()).hexdigest(),[]).append(str(p.relative_to(R)))
matched=[dict(r,training_paths=training_hashes[r['rgb_pixel_sha256']]) for r in selected_hashes if r['rgb_pixel_sha256'] in training_hashes]
counts=__import__('collections').Counter(r['rgb_pixel_sha256'] for r in selected_hashes)
(out/'pixel_overlap_audit.json').write_text(json.dumps({'selected_frames':len(selected_hashes),'unique_pixel_arrays':len(counts),'exact_training_pixel_matches':matched,'within_selected_duplicates':[{'sha256':k,'count':v} for k,v in counts.items() if v>1],'training_images_scanned':sum(map(len,training_hashes.values())),'limitation':'Exact pixel nonoverlap does not establish independent scene distribution; same8 fixed kitchen conditions and posthoc selection.'},indent=2)+'\n')

by_trial={}
for r in results:by_trial.setdefault(r['trial'],{})[r['method']]=r
common=[x for x in by_trial.values() if len(x)==2 and all(r['correct_selection_and_valid_3d'] for r in x.values())]
(out/'common_valid_errors.json').write_text(json.dumps({'n':len(common),'mean_error_mm':{m:float(np.mean([x[m]['base_link_error_mm'] for x in common])) if common else None for m in ['baseline','yolo11_finetuned']}},indent=2)+'\n')
