#!/usr/bin/env python3
"""Create labeled wall-clock, full-length presentation files; never trim raw missions.
Capture PTS must first pass video_decode with constant 0.04s cadence.
No audio. Raw captures copied unchanged and kept separately.
"""
import argparse,cv2,json,subprocess,hashlib,shutil,os
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--state',type=Path,default=Path('log/rc4_recording/current.json'));p.add_argument('--ids',nargs=3,required=True);a=p.parse_args();s=json.load(open(a.state));l=Path(s['logs']);d=Path(s['docs']);out=Path(s['windows']);font=cv2.FONT_HERSHEY_SIMPLEX
names={'mustard_bottle':'Mustard Bottle','salt_jar':'Salt Jar','tea_box':'Tea Box'};fps=25.;size=(1280,720)
def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for block in iter(lambda:f.read(8*1024*1024),b''):h.update(block)
 return h.hexdigest()
def probe(p):return json.loads(subprocess.check_output(['log/rc4_recording/bin/video_probe',str(p)],text=True))
def decode(p):return json.loads(subprocess.check_output(['log/rc4_recording/bin/video_decode',str(p)],text=True))
def writer(p):
 assert not p.exists(),p
 w=cv2.VideoWriter(str(p),cv2.VideoWriter_fourcc(*'avc1'),fps,size);assert w.isOpened();return w
def card(title,subtitle):
 import numpy as np
 im=np.full((720,1280,3),(29,23,20),dtype=np.uint8);cv2.putText(im,'MIE1075 | RC4',(65,150),font,1.2,(140,220,240),3,cv2.LINE_AA);cv2.putText(im,title,(65,290),font,1.35,(255,255,255),3,cv2.LINE_AA);cv2.putText(im,subtitle,(65,400),font,.48,(210,210,210),2,cv2.LINE_AA);cv2.putText(im,'Live Gazebo capture | original wall-clock speed | no audio',(65,560),font,.65,(190,190,190),2,cv2.LINE_AA);return im
combined=out/'MIE1075_three_objects_complete_demo.mp4';cw=writer(combined);chapters=[];outputs=[];combined_frame=0
try:
 for index,identifier in enumerate(a.ids,1):
  c=json.load(open(l/(identifier+'_capture.json')));target=c['target'];raw=Path(c['paths']['overview']);assert raw.exists();events=c['events'];start=next(x for x in events if x.get('action')=='start' and x['view']=='overview');stop=next(x for x in events if x.get('action')=='stop' and x['view']=='overview');info=probe(raw);decoded=decode(raw);assert decoded['decode_errors']==0 and decoded['nonmonotonic_frame_pts']==0 and abs(decoded['maximum_frame_gap_seconds']-.04)<.0001;assert info['width']==1280 and info['height']==720;assert abs(info['duration_seconds']-(stop['wall_begin']-start['wall_end']))<3,'Capture timeline differs from measured wall-clock duration'
  physical=json.load(open(d/identifier/'full_acceptance.json'));assert physical['three_object_initial_point_acceptance'],'Mission did not pass strict physical acceptance'
  original_request_audit=json.load(open(d/identifier/'perception_use_audit.json'));send_time_audit=json.load(open(d/identifier/'perception_event_time_supplement.json'));assert original_request_audit['checks']['every_accepted_pose_has_matching_fresh_request'] and send_time_audit['passed'],'Fresh requested target was not correlated with send event'
  fixture=json.load(open(l/(identifier+'_fixture')/'manifest.json'))
  session=Path(c['session']);request=json.load(open(session/'initial_request.json'));assert start['wall_end']<request['wall'],'Recording began after request';action=json.load(open(session/'mission_action_result.json'));clock=json.load(open(session/'clock.json'));post=[x for x in clock if float(x[0])<=stop['wall_begin']];assert post,'No clock correlation';assert post[-1][1]-action['finished_sim']>=10,'Video ended before10sim after completed stow';
  rows=json.load(open(d/identifier/'object_timeseries.json'));visible_post=[x for x in rows if x['sim']>=action['finished_sim'] and x['wall']<=stop['wall_begin']];visible_stability=visible_post[-1]['sim']-visible_post[0]['sim'];assert visible_stability>=10,'Physical post-retreat evidence inside clip shorter than10sim'
  # Actual emitted feedback, not inferred recognition or fabricated stage boxes.
  feedback=json.load(open(session/'feedback.json'));phases=[]
  for e in feedback:
   msg=e.get('msg',e);step=msg.get('current_step') or msg.get('step') or e.get('step');
   if step:phases.append((float(e['wall']),str(step)))
  individual=out/(target+'_full.mp4');w=writer(individual)
  notice='Independent trial - scene reset before this request' if index>1 else 'Independent trial - initial pose (-4, 0, yaw 0)'
  intro=card('Mission %d - %s'%(index,names[target]),notice)
  for _ in range(75):cw.write(intro);combined_frame+=1
  chapter_start=combined_frame/fps;cap=cv2.VideoCapture(str(raw));n=0;phase_index=0;phase='Initial pose / before target request'
  while True:
   ok,im=cap.read()
   if not ok:break
   wall=start['wall_end']+n/fps
   while phase_index<len(phases) and phases[phase_index][0]<=wall:phase=phases[phase_index][1];phase_index+=1
   if wall>=request['wall'] and phase_index==0:phase='Requested '+target+' | initial Nav2 journey'
   # Labels occupy exterior floor margins, not object crops or invented boxes.
   cv2.rectangle(im,(0,0),(1280,48),(22,22,22),-1);cv2.putText(im,'%s | Layout %s | RC4 | independent trial'%(names[target],c['arrangement']),(20,32),font,.7,(255,255,255),2,cv2.LINE_AA)
   cv2.rectangle(im,(0,660),(1280,720),(22,22,22),-1);cv2.putText(im,'Wall +%05.1fs | %s'%(n/fps,phase),(20,684),font,.53,(255,255,255),1,cv2.LINE_AA);cv2.putText(im,'Live external view | 1x wall time | small-gap release then settling',(20,710),font,.48,(210,210,210),1,cv2.LINE_AA)
   w.write(im);cw.write(im);n+=1;combined_frame+=1
  cap.release();w.release();assert n==decoded['fully_decoded_frames'];assert n/fps>=info['duration_seconds']-.1
  raw_copy=out/'raw'/raw.name
  if not raw_copy.exists():shutil.copy2(raw,raw_copy)
  assert sha(raw_copy)==sha(raw),'Existing raw copy differs; never overwrite'
  chapters.append({'title':'Mission %d - %s'%(index,names[target]),'start_seconds':chapter_start,'end_seconds':combined_frame/fps,'reset_notice':notice,'trial_id':identifier})
  outputs.append({'trial_id':identifier,'class':target,'layout':c['arrangement'],'original_perception_use_audit_passed':original_request_audit['passed'],'request_send_time_supplement_passed':send_time_audit['passed'],'perception_method':fixture['method'],'perception_route':fixture.get('perception_route_description'),'file':individual.name,'raw_file':str(raw_copy.relative_to(out)),'raw_sha256':sha(raw_copy),'raw_probe':info,'raw_full_decode':decoded,'capture_start_wall_interval':[start['wall_begin'],start['wall_end']],'capture_stop_wall_interval':[stop['wall_begin'],stop['wall_end']],'request_wall':request['wall'],'mission_finished_wall':action['finished_wall'],'mission_finished_sim':action['finished_sim'],'recorded_post_stow_sim_seconds':post[-1][1]-action['finished_sim'],'recorded_physical_stability_sim_seconds':visible_stability,'recorded_physical_max_tilt_deg':max(x['tilt_deg'] for x in visible_post),'encoder':json.load(open(c['encoder_metadata'])),'presentation_frames':n,'presentation_duration_seconds':n/fps,'physical_acceptance_path':str(d/identifier/'full_acceptance.json'),'capture_manifest':str(l/(identifier+'_capture.json'))})
  print('ASSEMBLED',target,n,flush=True)
finally:cw.release()
manifest={'scope':'NEW demonstration cohort; not part of historical RC4 18/18','control_source':'95aae57812c836dca865d907e3b880b5cfcc4d83','source_head':'12019fcd107ad7b87d30ab8a8b5bd16150980745','capture_method':'Live GZ spectator image subscriber, independent OpenCV H264 encoder; no control input','timing':'wall-clock CFR25; acquisition and encoding timestamp ledger; held frames retain gaps. Every decoded source frame retained in order, no speed-up','resolution_note':'1280x720 native overview; no upscaling','audio':False,'chapters':chapters,'outputs':outputs,'combined':{'file':combined.name,'frames':combined_frame,'duration_seconds':combined_frame/fps,'title_cards_seconds':3*3,'embedded_mp4_chapter_metadata':False,'note':'Three labeled complete visual chapters; each starts with a three-second independent-reset card.'}}
for p in [out/'RECORDING_MANIFEST.json',d/'RECORDING_MANIFEST.json']:p.write_text(json.dumps(manifest,indent=2)+'\n')
print(out/'RECORDING_MANIFEST.json')
