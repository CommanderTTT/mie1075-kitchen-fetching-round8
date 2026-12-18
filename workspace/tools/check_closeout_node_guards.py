#!/usr/bin/env python3
"""Actual node methods + saved real RGB-D, mocked clock/TF; no DDS/actions."""
import argparse,json,pathlib,time,types,copy
import numpy as np
from scipy.spatial.transform import Rotation
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from rclpy.clock_type import ClockType
from tf2_ros import LookupException
from message_filters import SimpleFilter,TimeSynchronizer
from perception_stage2.node import PerceptionNode
R=pathlib.Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('--evidence-root',type=pathlib.Path,required=True);a=p.parse_args();D=a.evidence_root.resolve();old=json.load(open(R/'docs/verification/three_object_completion_20261028/F11_mustard_B_v7/saved_frame_candidate_replay.json'));d=np.load(old['source_frame']);bridge=CvBridge();rgb=bridge.cv2_to_imgmsg(d['rgb'],encoding='bgr8');depth=bridge.cv2_to_imgmsg(d['depth'],encoding='32FC1')
for m in [rgb,depth]:m.header.frame_id='wrist_camera_link';m.header.stamp.sec=99;m.header.stamp.nanosec=900000000
info=CameraInfo();info.width=rgb.width;info.height=rgb.height;info.k=d['k'].tolist();info.header.frame_id=rgb.header.frame_id
class Pub:
 def __init__(self):self.values=[]
 def publish(self,m):self.values.append(m)
class TF:
 def __init__(self):self.available=True;self.calls=[]
 def lookup_transform(self,target,source,stamp,**kw):
  self.calls.append(stamp.nanoseconds)
  if not self.available:raise LookupException('No exact-time transform')
  m=TransformStamped();m.header.frame_id=target;m.child_frame_id=source;m.header.stamp=stamp.to_msg();t=d['transform'];m.transform.translation.x,m.transform.translation.y,m.transform.translation.z=t[:3,3].tolist();m.transform.rotation.x,m.transform.rotation.y,m.transform.rotation.z,m.transform.rotation.w=Rotation.from_matrix(t[:3,:3]).as_quat().tolist();return m
params={'method':'baseline','target_class':'mustard_bottle','optical_frame':'wrist_camera_depth_optical_frame','output_frame':'base_link','capture_dir':''};n=types.SimpleNamespace(requested='mustard_bottle',active_route='baseline',request_id='old',request_error=None,detector_error=None,detector=None,info=info,pending=None,last_pair=time.monotonic(),bridge=bridge,tf=TF(),scene_guard=None,results=Pub(),poses=Pub(),get_parameter=lambda k:types.SimpleNamespace(value=params[k]),get_clock=lambda:types.SimpleNamespace(now=lambda:Time(seconds=100,clock_type=ClockType.ROS_TIME)))
n.publish=lambda result,stamp=None:PerceptionNode.publish(n,result,stamp)
def tick(r=rgb,z=depth):PerceptionNode.pair(n,r,z);PerceptionNode.tick(n);return json.loads(n.results.values[-1].data)
checks={};r=tick();assert r['success'] and r['raw_candidate_count']==2 and r['candidate_count']==1;checks['fresh_exact_time_success']=r['status'];assert n.tf.calls[-1]==99900000000
r2=copy.deepcopy(rgb);r2.header.stamp.sec=97;before=len(n.poses.values);r=tick(r2,depth);assert r['status']=='STALE_OBSERVATION' and len(n.poses.values)==before;checks['stale_rejected']=r['status']
r2=copy.deepcopy(rgb);r2.header.stamp.sec=103;r=tick(r2,depth);assert r['status']=='STALE_OBSERVATION';checks['future_rejected']=r['status']
z=copy.deepcopy(depth);z.width-=1;r=tick(rgb,z);assert r['status']=='UNALIGNED_DIMENSIONS';checks['dimensions_rejected']=r['status']
z=copy.deepcopy(depth);z.header.frame_id='wrong_depth_frame';r=tick(rgb,z);assert r['status']=='UNALIGNED_FRAMES';checks['frame_mismatch_rejected']=r['status']
n.tf.available=False;r=tick();assert r['status']=='TF_UNAVAILABLE';checks['missing_exact_TF_rejected']=r['status'];n.tf.available=True
# A new request clears a pending old success. No valid output until a new pair.
PerceptionNode.pair(n,rgb,depth);before=len(n.poses.values);PerceptionNode.request(n,String(data=json.dumps({'class':'mustard_bottle','route':'baseline','request_id':'new-request'})));assert n.pending is None;PerceptionNode.tick(n);assert len(n.poses.values)==before;r=tick();assert r['success'] and r['request_id']=='new-request';checks['old_pending_cannot_cross_request']=True
PerceptionNode.request(n,String(data=json.dumps({'class':'mustard_bottle','route':'yolo11','request_id':'wrong-route'})));before=len(n.poses.values);PerceptionNode.tick(n);r=json.loads(n.results.values[-1].data);assert r['status']=='INVALID_STAGED_REQUEST' and len(n.poses.values)==before;checks['wrong_route_rejected']=r['status']
afilter,bfilter=SimpleFilter(),SimpleFilter();sync=TimeSynchronizer([afilter,bfilter],30);pairs=[];sync.registerCallback(lambda r,z:pairs.append((r,z)));z=copy.deepcopy(depth);z.header.stamp.nanosec+=1;afilter.signalMessage(rgb);bfilter.signalMessage(z);assert not pairs;bfilter.signalMessage(depth);assert len(pairs)==1;checks['actual_TimeSynchronizer_mismatched_stamp_rejects']=True
(D/'node_guard_regression.json').write_text(json.dumps({'passed':True,'checks':checks,'scope':'Actual PerceptionNode methods and TimeSynchronizer on saved wrist frames; clock/TF mocks; no running ROS graph or physical execution, not a replacement for online verification','source_frame':old['source_frame']},indent=2)+'\n');print(checks)
