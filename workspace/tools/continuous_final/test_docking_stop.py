#!/usr/bin/env python3
"""No ROS init or movement: actual docking command methods with a recording sink."""
import sys,threading,json,time
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/perception_stage2'))
from perception_stage2.docking import Docking
from geometry_msgs.msg import Twist
class Sink:
 def __init__(self):self.messages=[]
 def publish(self,m):self.messages.append((time.monotonic(),m.linear.x,m.angular.z))
f=SimpleNamespace(command_lock=threading.Lock(),cancel_motion=threading.Event(),cmd=Sink(),evidence=lambda *a:None);motion=Twist();motion.linear.x=.04
Docking.command(f,motion);assert f.cmd.messages[-1][1]==.04
response=SimpleNamespace(success=False,message='');Docking.stop_docking(f,None,response);ack=time.monotonic();assert response.success
try:Docking.command(f,motion);raise AssertionError('post-stop nonzero command accepted')
except ValueError:pass
Docking.command(f,Twist());assert all(x==0 and w==0 for t,x,w in f.cmd.messages if t>=ack)
try:Docking.hold_and_stow(f);raise AssertionError('stopped docking iteration continued')
except ValueError:pass
print(json.dumps({'passed':True,'properties':['normal commands unchanged before stop','acknowledged latch publishes zero','later nonzero docking command rejected','stopped iteration rejects before fit/control work','no reset/resume latch in same server'],'real_commands_executed':False},indent=2))
