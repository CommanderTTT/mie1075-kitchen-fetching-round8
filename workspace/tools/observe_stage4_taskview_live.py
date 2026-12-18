#!/usr/bin/env python3
"""Live class requests and result recording only; no navigation/manipulation commands."""
import os,json,time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
R=Path(__file__).resolve().parents[1];out=Path(os.environ['PERCEPTION_EVIDENCE']);assert out.is_relative_to(R);rclpy.init();n=rclpy.create_node('taskview_live_requests',parameter_overrides=[Parameter('use_sim_time',value=True)]);records=[];clocks=[];requests=[];start=time.monotonic();ready=None;last=-1.;pub=n.create_publisher(String,'/perception/request',10)
def receive(m):records.append({'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'result':json.loads(m.data)})
n.create_subscription(String,'/perception/result',receive,10);n.create_subscription(Clock,'/clock',lambda m:clocks.append([time.monotonic(),m.clock.sec+m.clock.nanosec*1e-9]),10)
try:
 while time.monotonic()-start<43:
  rclpy.spin_once(n,timeout_sec=.05)
  if ready is None and any('observation_stamp' in r['result'] for r in records) and n.count_subscribers('/perception/request')>0:ready=time.monotonic()
  if ready is not None and time.monotonic()-last>1.:
   cls=['yellow_cylinder','blue_box','green_cylinder','yellow_cylinder'][min(3,int((time.monotonic()-ready)/8))];pub.publish(String(data=cls));requests.append({'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'class':cls});last=time.monotonic()
except KeyboardInterrupt:pass
finally:
 for name,data in [('live_results.json',records),('clock_samples.json',clocks),('request_events.json',requests)]:
  with (out/name).open('w') as f:json.dump(data,f,indent=2);f.flush();os.fsync(f.fileno())
 n.destroy_node();rclpy.try_shutdown()
