#!/usr/bin/env python3
"""Saved paired inference + explicit visual-review visibility labels. Never infer or train."""
import json,csv,hashlib
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];base=R/'docs/verification/stage4';out=base/'formal_resume_20261026';out.mkdir(exist_ok=True)
annotations=[];paired=[]
for pilot in ['pilot1','pilot2']:
 methods={k:json.loads((base/f'new_pickup_frames/{pilot}/{k}/results.json').read_text()) for k in ['baseline','yolo11']};yolo={Path(x['frame']).stem:x for x in methods['yolo11']}
 for b in methods['baseline']:
  frame=Path(b['frame']).stem;absent=frame in ({'frame_00025','frame_00027'} if pilot=='pilot1' else {'frame_00026'});severe=pilot=='pilot2' and frame=='frame_00117'
  annotation={'pilot':pilot,'frame':frame,'target_visible':not absent,'visibility':'not_visible' if absent else ('severe_border_clipping' if severe else 'visible_partly_occluded_or_clipped'),'review_basis':'Visual review of saved RGB contact sheet and full-resolution frame117; independent of success/status. No new training/threshold tuning.','frame_sha256':b['frame_sha256'],'target_class':'yellow_cylinder'}
  annotations.append(annotation)
  for method,row in [('baseline',b),('yolo11',yolo[frame])]:
   assert row['frame_sha256']==b['frame_sha256']
   paired.append({**{k:annotation[k] for k in ['pilot','frame','target_visible','visibility']},'method':method,'candidates':row['candidate_count'],'candidate_review':'no_candidate' if not row['detections'] else ('target_top_cap_only_incomplete_extent' if method=='yolo11' else 'candidate_on_correct_target'),'success':row['success'],'status':row['status'],'position_error_mm':row.get('position_error_m',float('nan'))*1000,'latency_ms':row['latency_ms'],'confidence':row['confidence'],'rejections':row['rejections']})
(out/'visibility_annotations.json').write_text(json.dumps(annotations,indent=2)+'\n')
with (out/'task_view_paired_results.csv').open('w') as f:
 w=csv.DictWriter(f,lineterminator='\n',fieldnames=list(paired[0]));w.writeheader();w.writerows(paired)
summary=[]
for dataset in ['held_out','task_view']:
 for method in ['baseline','yolo11']:
  if dataset=='held_out':
   rows=json.loads((base/f'perception/{method}/results.json').read_text());visible=rows;valid=[x for x in rows if x['success']];errors=[x['position_error_m']*1000 for x in valid];lat=[x['latency_ms'] for x in rows]
   row={'dataset':dataset,'method':method,'images':8,'independent_arrangements_or_missions':2,'requests':len(rows),'visible_requests':24,'absent_target_requests':0,'any_target_class_candidate':sum(bool(x['detections']) for x in rows),'unique_correct_iou_ge_05':sum(x['correct_target_selection'] for x in rows),'valid_3d':len(valid),'valid_3d_among_visible':len(valid),'absent_false_positive_frames':None,'visible_no_candidate':sum(not x['detections'] for x in visible),'visible_geometry_rejection':sum(x['status']=='INVALID_GEOMETRY_OR_DEPTH' for x in visible),'ambiguous':sum(x['status']=='AMBIGUOUS_TARGET' for x in rows),'top_cap_only_response_frames':None}
  else:
   rows=[x for x in paired if x['method']==method];visible=[x for x in rows if x['target_visible']];valid=[x for x in visible if x['success']];errors=[x['position_error_mm'] for x in valid];lat=[x['latency_ms'] for x in rows]
   row={'dataset':dataset,'method':method,'images':15,'independent_arrangements_or_missions':2,'requests':15,'visible_requests':len(visible),'absent_target_requests':len(rows)-len(visible),'any_target_class_candidate':sum(x['candidates']>0 for x in rows),'unique_correct_iou_ge_05':None,'valid_3d':len(valid),'valid_3d_among_visible':len(valid),'absent_false_positive_frames':sum(x['candidates']>0 for x in rows if not x['target_visible']),'visible_no_candidate':sum(x['candidates']==0 for x in visible),'visible_geometry_rejection':sum(x['status']=='INVALID_GEOMETRY_OR_DEPTH' for x in visible),'ambiguous':sum(x['status']=='AMBIGUOUS_TARGET' for x in rows),'top_cap_only_response_frames':sum(x['candidate_review']=='target_top_cap_only_incomplete_extent' for x in rows)}
  row.update(mean_position_error_mm_on_valid=float(np.mean(errors)) if errors else None,median_position_error_mm_on_valid=float(np.median(errors)) if errors else None,median_latency_ms_all_requests=float(np.median(lat)),p95_latency_ms_all_requests=float(np.percentile(lat,95)));summary.append(row)
(out/'perception_comparison.json').write_text(json.dumps({'rows':summary,'unchanged_yolo_confidence_threshold':.25,'task_view_full_box_iou':'not annotated; semantic/top-cap review only, do not equate to held-out IoU success','task_view_invalids':'3 absent-target frames, 1 severely clipped visible frame; distinguish visible misses from absent negatives','no_retraining_or_new_inference':True,'paired_frames_hash_checked':True},indent=2)+'\n')
with (out/'perception_comparison.csv').open('w') as f:
 w=csv.DictWriter(f,lineterminator='\n',fieldnames=list(summary[0]));w.writeheader();w.writerows(summary)
print(json.dumps(summary,indent=2))

class_rows=[]
for method in ['baseline','yolo11']:
 data=json.loads((base/f'perception/{method}/results.json').read_text())
 for cls in sorted({x['requested_class'] for x in data}):
  rr=[x for x in data if x['requested_class']==cls];class_rows.append({'method':method,'class':cls,'visible_requests':len(rr),'unique_correct_iou05':sum(x['correct_target_selection'] for x in rr),'valid_3d':sum(x['success'] for x in rr),'ambiguous':sum(x['status']=='AMBIGUOUS_TARGET' for x in rr),'no_detection':sum(x['status']=='NO_DETECTION' for x in rr)})
with (out/'perception_per_class.csv').open('w') as f:
 w=csv.DictWriter(f,lineterminator='\n',fieldnames=list(class_rows[0]));w.writeheader();w.writerows(class_rows)
