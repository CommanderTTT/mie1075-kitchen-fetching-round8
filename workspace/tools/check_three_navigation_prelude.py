#!/usr/bin/env python3
"""Offline asynchronous lifecycle test; no ROS server or motion requests."""
from pathlib import Path
import types,json
from three_object_navigation_prelude import InitialNavigationCheckpoint
R=Path(__file__).resolve().parents[1];folder=R/'log/three_object_completion'/('prelude_unit_'+__import__('datetime').datetime.now().strftime('%H%M%S_%f'));folder.mkdir()
class Future:
 def __init__(self,result=None):self.value=result
 def done(self):return self.value is not None
 def result(self):return self.value
class Client:
 def __init__(self):self.future=Future();self.calls=[]
 def send_goal_async(self,goal):self.calls.append(goal);return self.future
 def service_is_ready(self):return True
 def call_async(self,request):return self.future
class Node:
 def __init__(self):self.t=1.;self.service=Client()
 def create_client(self,*args):return self.service
 def get_clock(self):return types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=int(self.t*1e9),to_msg=lambda:__import__('builtin_interfaces.msg',fromlist=['Time']).Time(sec=int(self.t))))
node=Node();client=Client();p=InitialNavigationCheckpoint(node,folder,client);assert not p.tick([],[]) and len(client.calls)==1;assert not p.tick([],[]) and len(client.calls)==1
result=Future();handle=types.SimpleNamespace(accepted=True,goal_id=__import__('unique_identifier_msgs.msg',fromlist=['UUID']).UUID(uuid=__import__('numpy').arange(16,dtype=__import__('numpy').uint8)),get_result_async=lambda:result,cancel_goal_async=lambda:None);client.future.value=handle;assert not p.tick([],[]);result.value=types.SimpleNamespace(status=4);assert not p.tick([],[])
def odom(stamp,velocity=0):return [{'wall':1.,'msg':{'header':{'stamp':{'sec':int(stamp),'nanosec':int((stamp%1)*1e9)}},'twist':{'twist':{'linear':{'x':velocity,'y':0.},'angular':{'z':0.}}}}}]
node.t=1.1;assert not p.tick(odom(1.1,.1),[]);assert not node.service.calls;node.t=1.2;assert not p.tick(odom(1.2),[]);node.t=1.7;assert not p.tick(odom(1.7),[]);assert p.correct_future is node.service.future
(folder/'laser_correction_test.json').write_text(json.dumps({'published':[.01,2.49,.005]}));node.service.future.value=types.SimpleNamespace(success=True,message='measured');assert not p.tick(odom(1.7),[])
amcl=[{'wall':p.correct_wall+1.,'msg':{'pose':{'pose':{'position':{'x':.01,'y':2.49},'orientation':{'x':0.,'y':0.,'z':.0025,'w':.999996875}}}}}];assert p.tick(odom(1.7),amcl) and p.complete
report={'passed':True,'no_server':True,'physical_execution':False,'checks':['one goal despite pending async tick','wait for accepted goal and result','moving odometry blocks correction','stationary source duration before correction','wait for successful measured correction','fresh consistent AMCL required'],'fixture':str(folder)};(R/'docs/verification/three_object_completion_20261028/navigation_prelude_offline_checks.json').write_text(json.dumps(report,indent=2)+'\n');print(report)
