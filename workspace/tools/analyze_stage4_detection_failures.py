#!/usr/bin/env python3
"""Saved-camera diagnostic only: no training, thresholds or evaluation labels changed."""
import os,json,csv,hashlib,subprocess
from pathlib import Path
import numpy as np,cv2,yaml
R=Path(__file__).resolve().parents[1];base=R/'docs/verification/stage4';out=base/'failure_analysis_20261026';out.mkdir(exist_ok=True)
records=json.loads((R/'datasets/perception_stage2/records.json').read_text());mapping=yaml.safe_load((R/'datasets/perception_stage2/data.yaml').read_text())['names'];args=yaml.safe_load((R/'runs/perception_stage2/yolo11n/args.yaml').read_text());visibility=json.loads((base/'formal_resume_20261026/visibility_annotations.json').read_text());visible={(x['pilot'],x['frame']):x for x in visibility};rows=[];caps=[];tiles=[]
for pilot in ['pilot1','pilot2']:
 methods={m:json.loads((base/f'new_pickup_frames/{pilot}/{m}/results.json').read_text()) for m in ['baseline','yolo11']};bs={Path(x['frame']).stem:x for x in methods['baseline']}
 for y in methods['yolo11']:
  key=Path(y['frame']).stem;b=bs[key];f=R/y['frame'];d=np.load(f.with_suffix('.npz'));meta=json.loads(f.read_text());im=d['rgb'];dep=d['depth'];T=d['transform'];k=d['k'];a=visible[pilot,key];assert y['frame_sha256']==b['frame_sha256']==hashlib.sha256(f.with_suffix('.npz').read_bytes()).hexdigest()
  # Diagnostic extent proposal only, never a new truth/evaluation label.
  binary=cv2.inRange(cv2.cvtColor(im,cv2.COLOR_BGR2HSV),np.array([15,80,50]),np.array([40,255,255]));cc,_=cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE);contour=max(cc,key=cv2.contourArea) if cc else None;extent=cv2.boundingRect(contour) if contour is not None else None
  row={'pilot':pilot,'frame':key,'visible':a['target_visible'],'visibility':a['visibility'],'rgb_shape':list(im.shape),'depth_shape':list(dep.shape),'rgb_depth_stamp_equal':meta['rgb_stamp']==meta['depth_stamp'],'intrinsics':k.tolist(),'tf_rotation_orthogonality_error':float(np.linalg.norm(T[:3,:3].T@T[:3,:3]-np.eye(3))),'tf_rotation_determinant':float(np.linalg.det(T[:3,:3])),'baseline_status':b['status'],'yolo_status':y['status'],'yolo_candidates':y['candidate_count'],'diagnostic_hsv_extent_not_truth':list(extent) if extent else None,'baseline_visible_height_m':b.get('visible_height'),'baseline_height_inference':b.get('height_inferred_from'),'yolo_rejections':y['rejections']}
  if extent and a['target_visible']:
   mask=np.zeros(dep.shape,np.uint8);cv2.drawContours(mask,[contour],-1,255,-1);yy,xx=np.nonzero((mask>0)&np.isfinite(dep)&(dep>.1)&(dep<3));row['visible_foreground_valid_depth_pixels']=len(xx);row['visible_foreground_median_depth_m']=float(np.median(dep[yy,xx])) if len(xx) else None;row['diagnostic_aspect_w_over_h']=extent[2]/extent[3]
  rows.append(row)
  for j,c in enumerate(y['detections']):
   x,z,w,h=c['bbox'];valid=np.isfinite(dep[z:z+h,x:x+w])&(dep[z:z+h,x:x+w]>.1)&(dep[z:z+h,x:x+w]<3);yy,xx=np.nonzero(valid);yy+=z;xx+=x;depth=dep[yy,xx].astype(float);initial=len(depth)
   if len(depth):
    bins=np.floor(depth/.04).astype(int);peak=np.bincount(bins).argmax();near=abs(depth-(peak+.5)*.04)<.12;xx,yy,depth=xx[near],yy[near],depth[near];pts=np.column_stack(((xx-k[2])*depth/k[0],(yy-k[5])*depth/k[4],depth));pts=pts@T[:3,:3].T+T[:3,3];height=float(np.ptp(np.percentile(pts[:,2],[2,98])))
   else:height=None
   cap={'pilot':pilot,'frame':key,'candidate_index':j,'bbox':c['bbox'],'confidence':c['confidence'],'pixels':w*h,'valid_depth_pixels':initial,'retained_foreground_pixels':len(depth),'observed_height_m':height,'minimum_required_height_m':.12,'physical_prior_height_m':.4,'diagnostic_hsv_bbox_height_ratio':h/extent[3] if extent else None,'recorded_rejection':y['rejections'][j]};caps.append(cap)
  if y['detections']:
   preview=im.copy()
   if extent:xx,yy,ww,hh=extent;cv2.rectangle(preview,(xx,yy),(xx+ww,yy+hh),(255,180,0),1)
   for c in y['detections']:
    x,z,w,h=c['bbox'];cv2.rectangle(preview,(x,z),(x+w,z+h),(0,0,255),2)
   cv2.putText(preview,pilot+' '+key+' YOLO red; cyan diagnostic extent',(5,20),0,.45,(255,255,255),1);cv2.imwrite(str(out/f'{pilot}_{key}_cap_diagnostic.png'),preview);tiles.append(cv2.resize(preview,(426,320)))
held=[]
for r in records:
 if r['split']!='test':continue
 for a in r['annotations']:
  if a['class']=='yellow_cylinder':x0,y0,x1,y1=a['bbox_xyxy'];held.append({'sample':r['name'],'w':x1-x0,'h':y1-y0,'aspect_w_over_h':(x1-x0)/(y1-y0)})
report={'source_head_before_analysis':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'recorded_dataset_class_mapping':mapping,'model_class_mapping_independently_checked':'Actual YOLO checkpoint loaded locally: 0 yellow_cylinder, 1 blue_box, 2 green_cylinder; wrapper resolves result.names rather than assuming reordered indices.','weights_sha256':hashlib.sha256((R/'runs/perception_stage2/yolo11n/weights/best.pt').read_bytes()).hexdigest(),'frozen_confidence_threshold':.25,'training_augmentation':{k:args.get(k) for k in ['epochs','imgsz','device','degrees','scale','fliplr','flipud','perspective','mosaic']},'held_out_yellow_boxes':held,'frames':rows,'cap_candidates':caps,'single_frame_confidence_gate':{m:{'geometrically_valid':sum(x['success'] for x in json.loads((base/f'perception/{m}/results.json').read_text())),'valid_and_confidence_ge_065':sum(x['success'] and x['confidence']>=.65 for x in json.loads((base/f'perception/{m}/results.json').read_text()))} for m in ['baseline','yolo11']},'dataset_hash_before':hashlib.sha256((R/'datasets/perception_stage2/records.json').read_bytes()).hexdigest(),'labels_or_weights_changed':False,'metric_scope':'12 visible/3 absent labels reused unchanged. HSV extent is diagnostic proposal, not an independent label or new IoU score. Only 4 cap boxes across 3 frames; original model inference not rerun.'}
(out/'yolo_breakdown.json').write_text(json.dumps(report,indent=2)+'\n')
with (out/'yolo_cap_geometry.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(caps[0]),lineterminator='\n');w.writeheader();w.writerows(caps)
if tiles:cv2.imwrite(str(out/'yolo_top_only_examples.png'),np.hstack(tiles))
print(json.dumps({'held_yellow_aspect_range':[min(x['aspect_w_over_h'] for x in held),max(x['aspect_w_over_h'] for x in held)],'cap_candidates':caps,'single_frame_confidence_gate':{m:{'geometrically_valid':sum(x['success'] for x in json.loads((base/f'perception/{m}/results.json').read_text())),'valid_and_confidence_ge_065':sum(x['success'] and x['confidence']>=.65 for x in json.loads((base/f'perception/{m}/results.json').read_text()))} for m in ['baseline','yolo11']},'all_saved_pairs_equal_stamp':all(x['rgb_depth_stamp_equal'] for x in rows)},indent=2))
