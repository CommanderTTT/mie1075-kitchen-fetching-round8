#!/usr/bin/env python3
"""Restore recorded planning scene, inspect collisions without commanding motion."""
import json,os
from pathlib import Path
import rclpy
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene,GetStateValidity
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
def fix(v):
 if isinstance(v,dict):return {k:(ord(x) if k=='operation' and isinstance(x,str) else fix(x)) for k,x in v.items()}
 if isinstance(v,list):return [fix(x) for x in v]
 return v
rclpy.init();n=rclpy.create_node('replay_supported_scene');root=Path(__file__).resolve().parents[1];source=root/'log/grasp_stage3/runtime/session_20261027_225758_735427/planning_scene_REFRESH_SUPPORTED_PAYLOAD.json';data=json.load(open(source))['response']['scene'];scene=PlanningScene();set_message_fields(scene,fix(data))
def call(typ,name,request):
 c=n.create_client(typ,name);assert c.wait_for_service(timeout_sec=15);f=c.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=15);assert f.done();return f.result()
q=ApplyPlanningScene.Request();q.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
q=GetStateValidity.Request();q.robot_state=scene.robot_state;q.group_name='';result=call(GetStateValidity,'/check_state_validity',q);out={'saved_scene':str(source),'result':message_to_ordereddict(result),'scope':'no-motion exact saved-state replay; support collision is NOT waived'};Path(os.environ['PLACE_PROBE_OUTPUT'],'supported_collision.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2));n.destroy_node();rclpy.shutdown()
