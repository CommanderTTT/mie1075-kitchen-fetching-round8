#!/usr/bin/env python3
"""Late-subscriber AMCL QoS observation on an existing stationary test. No commands."""
import argparse,json,os,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--session',type=Path);p.add_argument('--trial-output',type=Path);p.add_argument('--seconds',type=float,default=12);a=p.parse_args();assert bool(a.session)!=bool(a.trial_output)
if a.trial_output:
 deadline=time.monotonic()+60
 while time.monotonic()<deadline:
  pointer=a.trial_output/'session.json'
  if pointer.exists():
   candidate=Path(json.load(open(pointer))['session']);log=candidate/'startup.log'
   if log.exists() and 'createLaserObject' in log.read_text(errors='replace'):a.session=candidate;break
  time.sleep(.25)
 assert a.session is not None,'AMCL activation deadline, no probe claim'
 time.sleep(3)
env=json.load(open(a.session/'environment.json'));os.environ.update({k:v for k,v in env.items() if k in ['ROS_DOMAIN_ID','ROS_LOG_DIR','ROS_HOME','FASTDDS_BUILTIN_TRANSPORTS']})
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init();n=rclpy.create_node('closeout_readonly_amcl_qos_probe',parameter_overrides=[Parameter('use_sim_time',value=True)]);records={'volatile':[],'transient_local':[]};subscriptions=[]
for label,durability in [('volatile',DurabilityPolicy.VOLATILE),('transient_local',DurabilityPolicy.TRANSIENT_LOCAL)]:
 qos=QoSProfile(depth=10,durability=durability);subscriptions.append(n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m,label=label:records[label].append({'wall':time.monotonic(),'clock_sim':n.get_clock().now().nanoseconds*1e-9,'msg':message_to_ordereddict(m)}),qos))
start=time.monotonic();publisher_records=[]
while time.monotonic()-start<a.seconds:
 rclpy.spin_once(n,timeout_sec=.05)
 current=n.get_publishers_info_by_topic('/amcl_pose')
 if current:publisher_records=current
info=[{'node':p.node_name,'reliability':p.qos_profile.reliability.name,'durability':p.qos_profile.durability.name,'depth':p.qos_profile.depth} for p in publisher_records];result={'publishers':info,'received':records,'probe_started_wall':start,'scope':'Read-only late subscriber comparison, actual AMCL source messages, no initialpose publication, no motion, no truth input'};(a.session/'amcl_qos_probe.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({'publishers':info,'counts':{k:len(v) for k,v in records.items()}},indent=2));n.destroy_node();rclpy.shutdown()
