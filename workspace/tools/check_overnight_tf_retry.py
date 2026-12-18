#!/usr/bin/env python3
"""Deterministic failure-injection test of optional docking TF stop/retry policy."""
import math,json,types,copy
from pathlib import Path
import numpy as np
import perception_stage2.docking as m
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
R=Path(__file__).resolve().parents[1]
class Clock:
 def __init__(self):self.t=0
 def monotonic(self):return self.t
 def monotonic_ns(self):return int(self.t*1e9)
 def sleep(self,d):self.t+=d
class Scans:
 def __init__(self):self.i=0
 def __len__(self):return 12
 def __iter__(self):
  self.i+=1
  for k in range(12):
   s=LaserScan();s.header.stamp.sec=10+self.i;s.header.stamp.nanosec=k*1000000;yield s
class Dummy:
 def __init__(self,enabled,missing):
  self.require_stationary_start=False;self.retry_unavailable_scan_tf=enabled;self.scans=Scans();self.reference=None;self.state_trace_enabled=False;self.cmd=types.SimpleNamespace(publish=lambda x:self.commands.append(copy.deepcopy(x)));self.commands=[];self.logs=[];self.lookups=0;self.missing=missing;self.accepted=[]
 def hold_and_stow(self,**kw):pass
 def stationary_fit(self,*a):return np.array([4.5,3.18,math.pi/2]),[],next(iter(self.scans)).header.stamp
 def lookup_transform(self,*a):
  self.lookups+=1
  if self.lookups>1 and (self.missing is None or self.lookups-1<=self.missing):raise m.TransformException('injected exact-time TF unavailable')
  x=TransformStamped();x.transform.rotation.w=1.;return x
 def fit_scan(self,scan,prediction,**kw):self.accepted.append(prediction.tolist());return np.array([4.5,3.18,math.pi/2]),{}
 def footprint_safe(self,q):return True
 def evidence(self,k,v):self.logs.append((k,v))
 def publish_pose(self,*a):pass
 def get_logger(self):return types.SimpleNamespace(info=lambda *a:None,error=lambda *a:None)
 def get_clock(self):return types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=20_000_000_000))
old=m.time;rows=[]
try:
 for enabled,missing in [(False,None),(True,None),(True,1)]:
  m.time=Clock();d=Dummy(enabled,missing);res=types.SimpleNamespace(success=False,message='');m.Docking.precise(d,None,res,pickup=True);zeros=all(x.linear.x==0 and x.angular.z==0 for x in d.commands);skips=[x for k,x in d.logs if k=='precision_tf_skip'];final=next(v for k,v in d.logs if k=='precision_pickup');row={'enabled':enabled,'missing_count':missing,'success':res.success,'zero_velocity_all_commands':zeros,'skipped':len(skips),'lookups':d.lookups,'last_estimate':final['last_estimate'],'deadline_simulated_wall':m.time.t,'message':res.message};rows.append(row)
 assert not rows[0]['success'] and rows[0]['skipped']==0
 assert not rows[1]['success'] and rows[1]['skipped']==3 and rows[1]['lookups']==5
 assert rows[2]['success'] and rows[2]['skipped']==1
 assert all(x['zero_velocity_all_commands'] for x in rows)
finally:m.time=old
out=R/'docs/verification/stage4/overnight_reliability_speed/offline_tf_retry_test.json';out.write_text(json.dumps({'failure_injection':rows,'passed':True,'no_ros_or_robot_commands':True},indent=2)+'\n');print(out)
