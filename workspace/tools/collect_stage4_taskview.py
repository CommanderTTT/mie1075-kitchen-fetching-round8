#!/usr/bin/env python3
"""Perception-only capture: static fixture pose changes are preparation, not robot control."""
import os,time,json,math,shutil,threading
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean
from google.protobuf.json_format import MessageToDict
R=Path(__file__).resolve().parents[1];out=Path(os.environ['PERCEPTION_EVIDENCE']);manifest=json.loads((out/'manifest.json').read_text());selected=out/'selected';selected.mkdir();rclpy.init();n=rclpy.create_node('taskview_data_collector',parameter_overrides=[Parameter('use_sim_time',value=True)]);broad=TransformBroadcaster(n);gz=GzNode();poses={};lock=threading.Lock();current=manifest['views'][0];started=time.monotonic();records=[]
def receive(m):
 with lock:
  for p in MessageToDict(m,preserving_proto_field_name=True).get('pose',[]):poses[p['name']]=p
# Actual installed protobuf uses preserving_proto_field_name (singular).
gz.subscribe(Pose_V,'/world/simple_maze/pose/info',receive)
def tf():
 t=TransformStamped();t.header.stamp=n.get_clock().now().to_msg();t.header.frame_id='world';t.child_frame_id='base_footprint';t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=current[:3];t.transform.rotation.z=math.sin(current[3]/2);t.transform.rotation.w=math.cos(current[3]/2);broad.sendTransform(t)
n.create_timer(.05,tf)
def spin(duration):
 end=time.monotonic()+duration
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
try:
 while (n.get_clock().now().nanoseconds<5e9 or not list((out/'frames').glob('*.npz'))) and time.monotonic()-started<35:spin(.1)
 for i,view in enumerate(manifest['views']):
  current=view;req=Pose();req.name='mobile_manipulator';req.position.x,req.position.y,req.position.z=view[:3];req.orientation.z=math.sin(view[3]/2);req.orientation.w=math.cos(view[3]/2);ok,reply=gz.request('/world/simple_maze/set_pose',req,Pose,Boolean,5000)
  attempts=[{'view':i,'ok':ok,'reply':bool(reply.data) if reply is not None else None}]
  for retry in range(2):
   if ok and reply is not None and reply.data:break
   spin(.5);ok,reply=gz.request('/world/simple_maze/set_pose',req,Pose,Boolean,5000);attempts.append({'view':i,'retry':retry+1,'ok':ok,'reply':bool(reply.data) if reply is not None else None})
  with (out/'fixture_pose_requests.jsonl').open('a') as f:f.write(json.dumps(attempts)+'\n')
  assert ok and reply is not None and reply.data,'Fixture set_pose failed after bounded transport retry'
  stamp=n.get_clock().now().nanoseconds*1e-9;spin(.7);deadline=time.monotonic()+5;chosen=None
  while time.monotonic()<deadline:
   spin(.08)
   for f in sorted((out/'frames').glob('*.json'),reverse=True):
    try:m=json.loads(f.read_text())
    except (ValueError,OSError):continue
    st=m['rgb_stamp'][0]+m['rgb_stamp'][1]*1e-9
    if st>stamp+.4 and f.with_suffix('.npz').exists():chosen=f;break
   if chosen:break
  assert chosen,'No fresh paired frame';spin(.1)
  with lock:truth=json.loads(json.dumps(poses))
  assert 'mobile_manipulator' in truth, 'Missing observed fixture pose'
  qr=truth['mobile_manipulator'].get('orientation',{});yaw=math.atan2(2*qr.get('w',1.)*qr.get('z',0.),1-2*qr.get('z',0.)**2);assert abs((yaw-view[3]+math.pi)%(2*math.pi)-math.pi)<.005,'Fixture yaw mismatch'
  actual=truth['mobile_manipulator']['position'];assert math.dist([actual.get(k,0) for k in 'xyz'],view[:3])<.005,'Fixture pose did not update'
  dest=selected/f'view_{i:02d}';shutil.copy2(chosen,dest.with_suffix('.json'));shutil.copy2(chosen.with_suffix('.npz'),dest.with_suffix('.npz'));row={'view':i,'spawn':view,'rgb_stamp':m['rgb_stamp'],'source_frame':chosen.name,'truth':truth,'scenario_preparation_only':True};dest.with_suffix('.truth.json').write_text(json.dumps(row,indent=2)+'\n');records.append(row);(out/'collection_progress.json').write_text(json.dumps({'frames':len(records),'sim':n.get_clock().now().nanoseconds*1e-9}))
 (out/'collection_done.json').write_text(json.dumps({'success':True,'frames':len(records),'wall_seconds':time.monotonic()-started,'no_nav_arm_gripper_commands':True,'fixture_repositions':len(records)},indent=2)+'\n')
except Exception as e:
 (out/'collection_done.json').write_text(json.dumps({'success':False,'error':type(e).__name__+': '+str(e),'frames':len(records)},indent=2)+'\n');raise
finally:n.destroy_node();rclpy.try_shutdown()
