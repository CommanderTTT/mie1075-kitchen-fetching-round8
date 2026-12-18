#!/usr/bin/env python3
"""Dedicated read-only Gazebo physical-pose evidence worker. NO ROS/control API.
Actual stamped packets only; no interpolation, correction, respawn or synthesis.
"""
import argparse,json,time,threading,os,gc
from pathlib import Path
from collections import deque
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from google.protobuf.json_format import MessageToDict
p=argparse.ArgumentParser();p.add_argument('--folder',type=Path,required=True);p.add_argument('--seconds',type=float,required=True);p.add_argument('--parent-pid',type=int,required=True);a=p.parse_args();assert os.getppid()==a.parent_pid,'Recording owner no longer exists';folder=a.folder.resolve();assert folder.is_relative_to(Path(os.environ['MIE1075_EVIDENCE_ROOT']).resolve());journal=folder/'continuous_journal';journal.mkdir(exist_ok=True);path=journal/'poses.jsonl';assert not path.exists(),'Never append a replacement worker to old evidence';stream=path.open('x',buffering=1);lock=threading.Lock();tail=deque(maxlen=100);start=time.monotonic();last=-1.;count=0;closed=False;topic='/world/simple_maze/pose/info';g=Node();maximum_gap=0.;last_source=None

def receive(msg):
 global last,count,maximum_gap,last_source
 now=time.monotonic()
 with lock:
  if closed or now-last<.010:return
  stamp=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9
  selected=[MessageToDict(v,preserving_proto_field_name=True) for v in msg.pose if v.name in ['salt_jar','mustard_bottle','tea_box','mobile_manipulator']]
  if not selected:return
  row={'wall':now,'sim':stamp,'source_sim':stamp,'clock_domain':'actual Gazebo source stamp; not cached ROS receipt time','poses':selected};stream.write(json.dumps(row,separators=(',',':'))+'\n');tail.append(row);last=now;count+=1
  if last_source is not None:maximum_gap=max(maximum_gap,stamp-last_source)
  last_source=stamp
assert g.subscribe(Pose_V,topic,receive)
def atomic(path,value):
 temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,separators=(',',':')));temp.replace(path)
last_sync=start
last_probe=start
subscription_retries=0
try:
 while time.monotonic()-start<a.seconds and os.getppid()==a.parent_pid and not (folder/'pose_capture.stop').exists():
  with lock:copy=list(tail);total=count;gap=maximum_gap
  now=time.monotonic()
  if total==0 and now-last_probe>=10. and subscription_retries<5:
   g.unsubscribe(topic)
   assert g.subscribe(Pose_V,topic,receive)
   subscription_retries+=1
   last_probe=now
  atomic(folder/'pose_capture_tail.json',{'rows':copy,'records':total,'maximum_source_gap_sim_s':gap,'subscription_retries':subscription_retries,'worker_pid':os.getpid(),'source':'dedicated actual Gazebo observer only; never robot control'})
  if time.monotonic()-last_sync>=1:
   with lock:stream.flush();os.fsync(stream.fileno())
   last_sync=time.monotonic()
  time.sleep(.04)
finally:
 with lock:closed=True;stream.flush();os.fsync(stream.fileno());stream.close()
 g.unsubscribe(topic);time.sleep(.2);del g;gc.collect();atomic(folder/'pose_capture_result.json',{'finalized':True,'exit_reason':('stop_requested' if (folder/'pose_capture.stop').exists() else ('parent_missing' if os.getppid()!=a.parent_pid else 'bounded_deadline')),'records':count,'maximum_source_gap_sim_s':maximum_gap,'subscription_retries':subscription_retries,'worker_pid':os.getpid(),'wall_seconds':time.monotonic()-start,'timing':'source stamped actual packets, cap100wallHz, no simulated states','only_read_only_Gazebo_subscription':topic})
