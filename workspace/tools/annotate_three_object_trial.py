#!/usr/bin/env python3
import os
"""Actual camera visual evidence; annotation never feeds mission control."""
import argparse,json
from pathlib import Path
import numpy as np,cv2
from perception_stage2.core import process
R=Path(__file__).resolve().parents[1];D=Path(os.environ.get('THREE_OBJECT_EVIDENCE_ROOT',str(R/'docs/verification/three_object_completion_20261028'))).resolve();p=argparse.ArgumentParser();p.add_argument('--id',required=True);a=p.parse_args();t=next(x for x in json.load(open(D/'trials.json')) if x['id']==a.id);s=Path(t['session']);classes=['mustard_bottle','salt_jar','tea_box'];found=None;manifest=json.load(open(s/'manifest.json'))
accepted=json.load(open(s/'accepted_targets.json'));h=accepted[0].get('msg',accepted[0])['header']['stamp'] if accepted else {'sec':0,'nanosec':0};reference=h['sec']+h['nanosec']*1e-9
files=[];skipped_orphans=[]
for file in (s/'frames').glob('*.npz'):
 if not file.with_suffix('.json').exists():skipped_orphans.append(str(file));continue
 meta=json.load(open(file.with_suffix('.json')));h=meta.get('observation_stamp',{});stamp=h.get('sec',0)+h.get('nanosec',0)*1e-9;files.append((abs(stamp-reference),file))
for _,file in sorted(files):
 d=np.load(file);results={c:process(d['rgb'],d['depth'],d['k'],d['transform'],c) for c in classes}
 if results[manifest['target_class']]['success'] and results[manifest['target_class']].get('candidate_count')==1:found=(file,d,results);break
assert found,'No single saved actual view with3valid visual annotations; do not fabricate';file,d,results=found;im=d['rgb'].copy();manifest=json.load(open(s/'manifest.json'))
for c,result in results.items():
 if not result.get('detections'):continue
 x,y,w,h=result.get('bbox',result['detections'][0]['bbox']);colour=(255,255,255) if c!=manifest['target_class'] else (255,80,80);cv2.rectangle(im,(x,y),(x+w,y+h),colour,2);cv2.putText(im,c+(' RGBD' if result['success'] else ' visible/no pose'),(x,max(12,y-5)),cv2.FONT_HERSHEY_SIMPLEX,.32,colour,1)
f=D/a.id;cv2.imwrite(str(f/'three_objects_actual_wrist_rgb.png'),im);(f/'visual_evidence.json').write_text(json.dumps({'source_frame':str(file),'skipped_orphan_npz_without_metadata':skipped_orphans,'actual_mission_method':manifest['method'],'requested_class':manifest['target_class'],'annotation_method':'classical color boxes on actual RGB-D; RGBD suffix means geometry passed, visible/no pose means explicit geometry rejection; not YOLO boxes or GUI screenshot','results':results,'stored_npz_encoding':'bgr8 as produced by cv_bridge; cv2.imwrite directly, no RGB/BGR swap','truth_used_for_annotation':False},indent=2)+'\n');print(f/'three_objects_actual_wrist_rgb.png')
