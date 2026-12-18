#!/usr/bin/env python3
"""Actual sampled wrist RGB-D frames plus explicitly evaluation-only base-path panel."""
import argparse,hashlib,json,os
from pathlib import Path
import cv2
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--id',required=True);a=p.parse_args();D=Path(os.environ['THREE_OBJECT_EVIDENCE_ROOT']);out=D/a.id
assert json.load(open(out/'full_acceptance.json'))['three_object_initial_point_acceptance'],'Requires verified full initial-point mission'
t=next(v for v in json.load(open(D/'trials.json')) if v['id']==a.id);s=Path(t['session']);clock=np.array(json.load(open(s/'clock.json')));initial=json.load(open(s/'initial_request.json'));outcome=json.load(open(s/'outcome.json'));finish=outcome.get('finished_sim');assert finish is not None
feedback=json.load(open(s/'feedback.json'));truth=json.load(open(s/'poses_ground_truth.json'));track=[]
for r in truth:
 obj=next((v for v in r['data'] if v['name']=='mobile_manipulator'),None)
 if obj:track.append((float(np.interp(r['wall'],clock[:,0],clock[:,1])),obj['position'].get('x',0),obj['position'].get('y',0)))
frames=[];skipped_missing_metadata=[]
for f in (s/'frames').glob('*.npz'):
 if not f.with_suffix('.json').exists():skipped_missing_metadata.append(str(f));continue
 m=json.load(open(f.with_suffix('.json')));st=m.get('observation_stamp',{});sim=st.get('sec',0)+st.get('nanosec',0)*1e-9
 if initial['sim']<=sim<=finish+20:frames.append((sim,f))
frames.sort();assert frames,'No actual wrist frames'
video=out/'sampled_full_mission.mp4';assert not video.exists();writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*'mp4v'),4,(1120,580));assert writer.isOpened();manifest=[]
def pixel(x,y):return (int(700+(x+5)*38),int(495-(y+5)*38))
for i,(sim,f) in enumerate(frames):
 image=np.load(f)['rgb'];canvas=np.zeros((580,1120,3),np.uint8);canvas[65:545,:640]=cv2.resize(image,(640,480))
 wall=float(np.interp(sim,clock[:,1],clock[:,0]));past=[r for r in feedback if r['wall']<=wall];phase=past[-1]['msg'].get('current_step','initial navigation') if past else 'initial navigation'
 cv2.putText(canvas,a.id+' | sim %.3fs'%sim,(10,22),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1);cv2.putText(canvas,str(phase),(10,47),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),1)
 cv2.putText(canvas,'Actual wrist camera (sampled)',(650,75),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
 cv2.putText(canvas,'Base path: independent evaluation',(650,100),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1)
 pts=[pixel(x,y) for st,x,y in track if st<=sim]
 if len(pts)>1:cv2.polylines(canvas,[np.array(pts)],False,(80,220,120),2);cv2.circle(canvas,pts[-1],5,(60,120,255),-1)
 cv2.circle(canvas,pixel(-4,0),5,(255,255,255),1)
 cv2.putText(canvas,'Snapshots at saved camera cadence, replay 4fps; NOT continuous video',(10,567),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1);writer.write(canvas);manifest.append({'index':i,'sim':sim,'source_npz':str(f),'source_sha256':hashlib.sha256(f.read_bytes()).hexdigest(),'phase':phase})
 if i in [0,len(frames)//2,len(frames)-1]:cv2.imwrite(str(out/('sampled_frame_%04d.png'%i)),canvas)
writer.release();cap=cv2.VideoCapture(str(video));count=int(cap.get(cv2.CAP_PROP_FRAME_COUNT));cap.release();assert count==len(frames)
meta={'trial':a.id,'control_source_commit':t.get('control_source_commit'),'source_commit':t['source_commit'],'raw_session':str(s),'frames':manifest,'frame_count':count,'skipped_orphan_npz_without_metadata':skipped_missing_metadata,'playback_fps':4,'max_saved_sim_gap_s':float(max(np.diff([x[0] for x in frames]),default=0)),'sha256':hashlib.sha256(video.read_bytes()).hexdigest(),'encoding':'saved npz bgr8 written directly, no channel swap','scope':'Actual wrist snapshots from ONE verified complete initial-point mission. Not continuous GUI video. Base path is independent recorded Gazebo evaluation, never runtime steering/localization. No focused-test footage substituted. Wrist FOV does not show every physical event; acceptance uses separate physical/contact/timestamp evidence.'}
(out/'sampled_visual_manifest.json').write_text(json.dumps(meta,indent=2)+'\n');print(video)
