#!/usr/bin/env python3
"""Read-only external-view capture. CFR wall clock retains gaps via repeated frames.
No ROS topics or services; spectator images never enter robot control.
"""
import argparse,os,time,json,signal,threading,collections
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import cv2,numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--metadata',type=Path,required=True);p.add_argument('--stop-file',type=Path,required=True);p.add_argument('--seconds',type=int,default=1000);a=p.parse_args();assert not a.output.exists();a.output.parent.mkdir(parents=True,exist_ok=True);cv2.setNumThreads(1)
frames=collections.deque(maxlen=150);lock=threading.Lock();stop=False;source_count=0
signal.signal(signal.SIGINT,lambda *_:globals().__setitem__('stop',True));signal.signal(signal.SIGTERM,lambda *_:globals().__setitem__('stop',True))
def callback(msg):
 global source_count
 now=time.monotonic()
 if msg.width!=1280 or msg.height!=720:return
 with lock:
  source_count+=1;frames.append((now,msg.header.stamp.sec+msg.header.stamp.nsec*1e-9,source_count,msg.width,msg.height,msg.step,bytes(msg.data),msg.pixel_format_type))
node=Node();assert node.subscribe(Image,'/recording/overview',callback);wait=time.monotonic()
while not frames and not stop and time.monotonic()-wait<90:time.sleep(.02)
assert frames,'No actual spectator images received'
start=time.monotonic();writer=cv2.VideoWriter(str(a.output),cv2.VideoWriter_fourcc(*'avc1'),25,(1280,720));assert writer.isOpened();meta={'start_wall':start,'start_utc':time.time(),'fps':25,'width':1280,'height':720,'codec_requested':'avc1','topic':'/recording/overview','timing':'wall-clock CFR25; missing sensor frames duplicated, never time-compressed','capture_ready':True,'first_source_wall':frames[0][0],'first_source_sim':frames[0][1]};a.metadata.write_text(json.dumps(meta,indent=2));stream=a.metadata.with_suffix('.frames.jsonl').open('w');n=0;previous=None;image=None;duplicates=0;maxage=0.;maxlag=0.;stop_at=None
try:
 while True:
  now=time.monotonic()
  if (stop or a.stop_file.exists() or now-start>a.seconds) and stop_at is None:stop_at=now
  target=start+n/25
  if stop_at is not None and target>stop_at:break
  if target>now:time.sleep(min(target-now,.02));continue
  with lock:
   eligible=[x for x in frames if x[0]<=target];frame=eligible[-1] if eligible else frames[0]
  wall,sim,sequence,width,height,step,data,pixel=frame
  if sequence!=previous:
   rgb=np.frombuffer(data,dtype=np.uint8).reshape(height,step)[:,:width*3].reshape(height,width,3);image=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR);previous=sequence
  else:duplicates+=1
  writer.write(image);lag=time.monotonic()-target;age=target-wall;maxage=max(maxage,age);maxlag=max(maxlag,lag);stream.write(json.dumps({'frame':n,'video_seconds':n/25,'target_wall':target,'source_wall':wall,'source_sim':sim,'source_sequence':sequence,'encode_lag_s':lag})+'\n')
  if n%25==0:stream.flush()
  n+=1
finally:
 writer.release();stream.close();meta.update(end_wall=time.monotonic(),stop_requested_wall=stop_at,frames=n,source_frames=source_count,duplicate_frames=duplicates,maximum_source_age_s=maxage,maximum_encode_lag_s=maxlag,duration_seconds=n/25,finalized=True);a.metadata.write_text(json.dumps(meta,indent=2));node.unsubscribe('/recording/overview')
print(json.dumps(meta),flush=True)
