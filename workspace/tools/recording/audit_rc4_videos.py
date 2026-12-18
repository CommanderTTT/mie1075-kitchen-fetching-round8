#!/usr/bin/env python3
"""Full decode, PTS/codec audit, contact-sheet and clock-correlated phase samples."""
import argparse,json,subprocess,hashlib,cv2,numpy as np
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--state',type=Path,default=Path('log/rc4_recording/current.json'));a=p.parse_args();s=json.load(open(a.state));out=Path(s['windows']);d=Path(s['docs']);l=Path(s['logs']);manifest=json.load(open(out/'RECORDING_MANIFEST.json'));images=out/'verification_frames';images.mkdir(exist_ok=True);results=[]
def run(tool,p):return json.loads(subprocess.check_output(['log/rc4_recording/bin/'+tool,str(p)],text=True))
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(8*1024*1024),b''):h.update(block)
 return h.hexdigest()
expected_frames={x['file']:x['presentation_frames'] for x in manifest['outputs']};expected_frames[manifest['combined']['file']]=manifest['combined']['frames'];expected_frames.update({x['raw_file']:x['raw_full_decode']['fully_decoded_frames'] for x in manifest['outputs']})
files=[out/x['file'] for x in manifest['outputs']]+[out/manifest['combined']['file']]+[out/x['raw_file'] for x in manifest['outputs']]
for path in files:
 info=run('video_probe',path);decode=run('video_decode',path);assert info['codec']=='h264' and info['pixel_format']=='yuv420p';assert decode['decode_errors']==0 and decode['nonmonotonic_frame_pts']==0 and info['nonmonotonic_dts']==0;assert info['reported_frames']==decode['fully_decoded_frames'];assert decode['fully_decoded_frames']==expected_frames[str(path.relative_to(out))],'Missing chapter or frame';assert abs(info['average_fps']-25)<.0001
 cap=cv2.VideoCapture(str(path));black=0;count=0
 while True:
  ok,im=cap.read()
  if not ok:break
  if im.mean()<4:black+=1
  count+=1
 cap.release();assert count==decode['fully_decoded_frames'];assert black==0
 result={'file':str(path.relative_to(out)),'size_bytes':path.stat().st_size,'sha256':sha(path),'probe':info,'decode':decode,'black_frames_mean_below4':black};results.append(result);print('VERIFIED',path.name,count,flush=True)
for entry in manifest['outputs']:
 c=json.load(open(entry['capture_manifest']));r=Path(c['session']);feedback=json.load(open(r/'feedback.json'));start=entry['capture_start_wall_interval'][1];times={'initial':max(0,entry['request_wall']-start-2),'pickup_navigation':max(0,entry['request_wall']-start+15),'final_stability':entry['presentation_duration_seconds']-2};
 for label,steps in {'grasp':['CLOSE'],'lift':['LIFT_OBJECT','LIFT_PICK','LIFT'],'transport':['NAVIGATE_TO_PLACE'],'release':['OPEN_GRIPPER_PLACE','OPEN_GRIPPER','RELEASE_OBJECT','RELEASE'],'retreat':['RETREAT_PLACE','CLEAR_RELEASE','STOW_ARM_PLACE']}.items():
  matching=[x for x in feedback if any(k in str(x.get('msg',{}).get('current_step','')) for k in steps)]
  if matching:times[label]=matching[len(matching)//2]['wall']-start
 release=d/entry['trial_id']/'release_support_diagnostics.json'
 if release.exists():
  rd=json.load(open(release))
  if rd.get('opening_feedback_wall') is not None:times['release']=rd['opening_feedback_wall']-start+.3
 cap=cv2.VideoCapture(str(out/entry['file']));tiles=[]
 for label,t in sorted(times.items(),key=lambda item:item[1]):
  cap.set(cv2.CAP_PROP_POS_MSEC,max(0,t)*1000);ok,im=cap.read();assert ok
  path=images/(entry['class']+'_'+label+'.jpg');cv2.imwrite(str(path),im);tile=cv2.resize(im,(640,360));cv2.putText(tile,label+' @ %.1fs'%t,(12,80),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,255),1,cv2.LINE_AA);tiles.append(tile)
 cap.release()
 while len(tiles)%2:tiles.append(np.zeros((360,640,3),np.uint8))
 sheet=np.vstack([np.hstack(tiles[i:i+2]) for i in range(0,len(tiles),2)]);cv2.imwrite(str(images/(entry['class']+'_contact_sheet.jpg')),sheet)
 encoder=entry['encoder'];samples=[json.loads(x) for x in Path(entry['capture_manifest']).with_name(entry['trial_id']+'_encoder.frames.jsonl').read_text().splitlines()];ages=np.array([x['target_wall']-x['source_wall'] for x in samples]);entry['image_source_age_percentiles_s']={str(q):float(np.percentile(ages,q)) for q in [50,95,99,100]};entry['representative_frame_seconds']=times
cap=cv2.VideoCapture(str(out/manifest['combined']['file']))
for i,chapter in enumerate(manifest['chapters'],1):
 for suffix,t in [('card',chapter['start_seconds']-1.5),('mission_start',chapter['start_seconds']+1),('mission_end',chapter['end_seconds']-1)]:
  cap.set(cv2.CAP_PROP_POS_MSEC,t*1000);ok,im=cap.read();assert ok;cv2.imwrite(str(images/('chapter%d_%s.jpg'%(i,suffix))),im)
cap.release()
manifest['video_validation']=results;manifest['all_outputs_fully_decoded']=True;manifest['review_note']='Contact sheets saved for human/assistant visual inspection; static waiting is preserved. Source-age and repeated-frame counts distinguish acquisition gaps from natural static scenes.'
for p in [out/'RECORDING_MANIFEST.json',d/'RECORDING_MANIFEST.json']:p.write_text(json.dumps(manifest,indent=2)+'\n')
with (out/'SHA256SUMS.txt').open('w') as f:
 for x in results:f.write(x['sha256']+'  '+x['file']+'\n')
print(images)
