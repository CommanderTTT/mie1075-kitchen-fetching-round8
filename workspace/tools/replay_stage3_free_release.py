#!/usr/bin/env python3
"""Read-only-on-robot recorded MoveIt replay. Services plan/check only, no execution."""
import json, os, time, math
from copy import deepcopy
from pathlib import Path
import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose, TransformStamped
from moveit_msgs.msg import PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetCartesianPath, GetStateValidity
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.spatial.transform import Rotation
from tf2_ros import StaticTransformBroadcaster
ROOT=Path(__file__).resolve().parents[1]
folder=Path(os.environ['PLACE_REPLAY_SESSION']).resolve();assert folder.is_relative_to(ROOT)
out=Path(os.environ['PLACE_PROBE_OUTPUT']).resolve();assert out.is_relative_to(ROOT)
record=json.loads((folder/'planning_scene_VERIFY_HIGH_PAYLOAD.json').read_text())
def fix(v):
 if isinstance(v,dict):return {k:(ord(x) if k=='operation' and isinstance(x,str) else fix(x)) for k,x in v.items()}
 if isinstance(v,list):return [fix(x) for x in v]
 return v
scene=PlanningScene();set_message_fields(scene,fix(record['response']['scene']));scene.is_diff=False
release_wall=json.loads((folder/'outcome.json').read_text())['finished_wall']
controller=min(json.loads((folder/'controller_states.json').read_text()),key=lambda x:abs(x['wall']-release_wall))['msg']
gripper=min(json.loads((folder/'gripper_states.json').read_text()),key=lambda x:abs(x['wall']-release_wall))['msg']
values=dict(zip(scene.robot_state.joint_state.name,scene.robot_state.joint_state.position))
values.update(zip(controller['joint_names'],controller['feedback']['positions']))
values.update(zip(gripper['joint_names'],gripper['feedback']['positions']))
scene.robot_state.joint_state.name=list(values);scene.robot_state.joint_state.position=list(values.values());scene.robot_state.joint_state.velocity=[]
if os.environ.get('RELEASE_CENTRE_REFRESH')=='1':
 scene.robot_state.attached_collision_objects[0].object.pose.position.y=(values['finger_left_joint']-values['finger_right_joint'])/2
rclpy.init();node=rclpy.create_node('stage3_recorded_scene_replay');pub=node.create_publisher(JointState,'/joint_states',10)
def publish():
 m=deepcopy(scene.robot_state.joint_state);m.header.stamp=node.get_clock().now().to_msg();pub.publish(m)
node.create_timer(.05,publish)
def call(kind,name,req):
 c=node.create_client(kind,name);assert c.wait_for_service(timeout_sec=12),name
 f=c.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=12)
 if not f.done():raise RuntimeError(name+' timeout')
 return f.result()
# The map transform is the recorded runtime estimate, never Gazebo truth.
snap=min(json.loads((folder/'tf_snapshots.json').read_text()),key=lambda x:abs(x['wall']-record['wall']))['transforms']['map<-base_footprint']
t=TransformStamped();set_message_fields(t,snap);t.header.stamp=node.get_clock().now().to_msg();br=StaticTransformBroadcaster(node);br.sendTransform(t)
for _ in range(20):rclpy.spin_once(node,timeout_sec=.05)
req=ApplyPlanningScene.Request();req.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',req).success

from moveit_msgs.srv import GetPositionFK
q=GetPositionFK.Request();q.header.frame_id='base_footprint';q.fk_link_names=['ur5e_tool0'];q.robot_state=scene.robot_state
pose=call(GetPositionFK,'/compute_fk',q).pose_stamped[0].pose
reference=deepcopy(q);reference_values=dict(zip(reference.robot_state.joint_state.name,reference.robot_state.joint_state.position));reference_values.update(zip(controller['joint_names'],controller['reference']['positions']));reference.robot_state.joint_state.name=list(reference_values);reference.robot_state.joint_state.position=list(reference_values.values());reference_pose=call(GetPositionFK,'/compute_fk',reference).pose_stamped[0].pose
r=Rotation.from_quat([getattr(pose.orientation,k) for k in ['x','y','z','w']]).as_matrix();payload=scene.robot_state.attached_collision_objects[0].object;payload.pose.position.y=(values['finger_left_joint']-values['finger_right_joint'])/2
payload.pose.position.x=.1
req=ApplyPlanningScene.Request();req.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
(out/'supported_reconstruction.json').write_text(json.dumps({'actual_tcp_base_m':[getattr(pose.position,k) for k in ['x','y','z']],'supported_model_center_tool_m':[getattr(payload.pose.position,k) for k in ['x','y','z']],'ground_truth_used_for_control':False},indent=2)+'\n')
if os.environ.get('PLACE_PROBE_CPP')=='1':
 import subprocess,signal
 from rclpy.action import ActionClient
 from pick_place_orchestrator.action import PickPlaceMission
 process=subprocess.Popen(['ros2','launch','pick_place_orchestrator','stage3_orchestrator.launch.py','tree:='+os.environ.get('PLACE_CPP_TREE','stage3_place_plan.xml')],stdout=(out/'cpp_startup.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
 try:
  client=ActionClient(node,PickPlaceMission,'/pick_place_mission')
  if not client.wait_for_server(timeout_sec=15):raise RuntimeError('plan-only server unavailable')
  goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='map';goal.pick_pose.pose.orientation.w=1.;goal.place_pose.header.frame_id='base_footprint';goal.place_pose.pose=reference_pose;goal.place_pose.pose.position.x+=float(os.environ.get('FREE_REFERENCE_OFFSET','0.0'))
  future=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,future,timeout_sec=5);handle=future.result();result=handle.get_result_async();rclpy.spin_until_future_complete(node,result,timeout_sec=45)
  if not result.done():raise RuntimeError('plan-only result timeout')
  (out/'cpp_result.json').write_text(json.dumps(message_to_ordereddict(result.result()),indent=2))
 finally:
  os.killpg(process.pid,signal.SIGINT)
  try:process.wait(timeout=4)
  except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=2)
 node.destroy_node();rclpy.try_shutdown();raise SystemExit(0)
