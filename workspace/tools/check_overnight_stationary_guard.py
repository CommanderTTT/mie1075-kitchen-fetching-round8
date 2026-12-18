#!/usr/bin/env python3
"""Failure-injection checks of measured-stop readiness, with no ROS graph."""
import json,types,threading,math
from pathlib import Path
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import perception_stage2.docking as m
class Clock:
 def __init__(self):self.t=10.
 def monotonic(self):return self.t
 def sleep(self,d):self.t+=d
class Dummy:
 def __init__(self,clock,mode):self.c=clock;self.mode=mode;self.lock=threading.Lock();self.cmd=types.SimpleNamespace(publish=lambda v:self.commands.append(v));self.commands=[];self.logs=[];self.checks=0;self.buffer=types.SimpleNamespace(can_transform=lambda *a:mode!='missing_tf')
 @property
 def base_odom(self):
  if self.mode=='missing_odom':return None
  t=self.c.t;st=t-1 if self.mode=='stale_odom' else t;o=Odometry();o.header.stamp.sec=int(st);o.header.stamp.nanosec=round((st-int(st))*1e9);o.pose.pose.orientation.w=1.
  o.twist.twist.angular.z=-.5 if self.mode=='rotating' or (self.mode=='moving_then_stopped' and t<10.2) else 0.
  o.pose.pose.position.x=(t-10)*.02 if self.mode=='pose_drift' else 0.;return o
 @property
 def scans(self):
  ts=self.c.t if self.mode!='old_laser' else 9.
  a=[]
  for i in range(12):
   t=ts-(11-i)*.033;x=LaserScan();x.header.stamp.sec=int(t);x.header.stamp.nanosec=round((t-int(t))*1e9);a.append(x)
  return a
 def hold_and_stow(self,**kw):self.checks+=1
 def get_clock(self):return types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=int(self.c.t*1e9)))
 def evidence(self,k,v):self.logs.append(v)
old=m.time;rows=[]
try:
 for mode in ['moving_then_stopped','rotating','missing_odom','stale_odom','missing_tf','old_laser','pose_drift']:
  c=Clock();m.time=c;d=Dummy(c,mode)
  try:m.Docking.wait_stationary_base(d,pickup=True);passed=True
  except ValueError:passed=False
  row={'case':mode,'passed_gate':passed,'elapsed_virtual_wall':c.t-10,'fresh_arm_checks':d.checks,'zero_velocity_only':all(x.linear.x==0 and x.angular.z==0 for x in d.commands)};rows.append(row)
  assert passed==(mode=='moving_then_stopped');assert row['zero_velocity_only'];assert .5<=row['elapsed_virtual_wall']<=5.03
finally:m.time=old
out=Path(__file__).resolve().parents[1]/'docs/verification/stage4/overnight_reliability_speed/offline_stationary_guard_test.json';out.write_text(json.dumps({'passed':True,'no_ros_or_robot_commands':True,'cases':rows},indent=2)+'\n');print(out)
