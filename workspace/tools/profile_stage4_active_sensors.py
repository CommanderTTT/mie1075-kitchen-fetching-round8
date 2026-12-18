#!/usr/bin/env python3
"""Ten-second read-only sensor-rate audit in an existing task-owned ROS domain."""
import argparse,os,json,time
from pathlib import Path
R=Path(__file__).resolve().parents[1];p=argparse.ArgumentParser();p.add_argument('pointer');a=p.parse_args();s=Path(json.load(open(R/a.pointer))['session']);assert s.is_relative_to(R);env=json.load(open(s/'environment.json'));os.environ.update({k:env[k] for k in ['ROS_DOMAIN_ID','FASTDDS_BUILTIN_TRANSPORTS']});os.environ['ROS_LOG_DIR']=str(s/'sensor_audit_ros')
import rclpy
from sensor_msgs.msg import Image,CameraInfo
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('stage4_readonly_sensor_audit');rows={k:[] for k in ['rgb','depth','info']};samples={}
def get(key):
 def receive(m):
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;rows[key].append([time.monotonic(),stamp]);samples[key]={'frame':m.header.frame_id,'width':m.width,'height':m.height}
  if key=='info':samples[key]['k']=list(m.k)
 return receive
for key,topic,typ in [('rgb','/wrist_camera/image',Image),('depth','/wrist_camera/depth_image',Image),('info','/wrist_camera/camera_info',CameraInfo)]:n.create_subscription(typ,topic,get(key),qos_profile_sensor_data)
start=time.monotonic()
while time.monotonic()-start<10:rclpy.spin_once(n,timeout_sec=.05)
summary={}
for key,rr in rows.items():summary[key]={'messages':len(rr),'source_rate_hz':(len(rr)-1)/(rr[-1][1]-rr[0][1]) if len(rr)>1 and rr[-1][1]>rr[0][1] else None,'wall_rate_hz':(len(rr)-1)/(rr[-1][0]-rr[0][0]) if len(rr)>1 else None,**samples.get(key,{})}
(s/'sensor_rate_audit.json').write_text(json.dumps({'summary':summary,'raw_timestamps':rows,'configured_sensor_rate_hz':30,'scope':'short passive sample during existing observation trial, no commands'},indent=2)+'\n');n.destroy_node();rclpy.try_shutdown();print(json.dumps(summary))
