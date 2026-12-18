#!/usr/bin/env python3
import json,time,os
from pathlib import Path
import rclpy
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter,ParameterValue,ParameterType
rclpy.init();n=rclpy.create_node('perception_evidence');folder=Path(os.environ['PERCEPTION_EVIDENCE']);records=[];clocks=[];start=time.monotonic();last=-1
client=n.create_client(SetParameters,'/target_perception/set_parameters');fault_done=False;restore_done=False
pub=n.create_publisher(String,'/perception/request',10)
n.create_subscription(String,'/perception/result',lambda m:records.append(json.loads(m.data)),10)
n.create_subscription(Clock,'/clock',lambda m:clocks.append([time.monotonic(),m.clock.sec+m.clock.nanosec*1e-9]),10)
try:
 while time.monotonic()-start<65:
  slot=int((time.monotonic()-start)/10)
  if slot!=last:pub.publish(String(data=['yellow_cylinder','blue_box','green_cylinder','absent_class'][slot%4]));last=slot
  elapsed=time.monotonic()-start
  if os.environ.get('PERCEPTION_FAULT_TF')=='1' and client.service_is_ready():
   if elapsed>24 and not fault_done:
    client.call_async(SetParameters.Request(parameters=[Parameter(name='output_frame',value=ParameterValue(type=ParameterType.PARAMETER_STRING,string_value='missing_test_frame'))]));fault_done=True
   if elapsed>28 and not restore_done:
    client.call_async(SetParameters.Request(parameters=[Parameter(name='output_frame',value=ParameterValue(type=ParameterType.PARAMETER_STRING,string_value='base_link'))]));restore_done=True
  rclpy.spin_once(n,timeout_sec=.1)
except KeyboardInterrupt:pass
finally:
 (folder/'live_results.json').write_text(json.dumps(records,indent=2));(folder/'clock_samples.json').write_text(json.dumps(clocks));n.destroy_node();rclpy.try_shutdown()
