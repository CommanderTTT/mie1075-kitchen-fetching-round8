#!/usr/bin/env python3
"""Offline actual optimizer-monitor readback test, no Gazebo/robot commands."""
import os,json,time,signal,subprocess
from pathlib import Path
import yaml,rclpy
from rclpy.node import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path(__file__).resolve().parents[2];out=Path(os.environ['PLACE_PROBE_OUTPUT']);rclpy.init();n=Node('optimizer_scene_probe');cfg=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(mappings={'ros2_control_hardware_type':'mock'}).to_moveit_configs().to_dict();cfg.update(use_sim_time=False,continuous_scene_audit=True);params=out/'optimizer.yaml';params.write_text(yaml.safe_dump({'/**':{'ros__parameters':cfg}}));p=subprocess.Popen(['ros2','run','base_placement_optimizer','optimizer_node_exe','--ros-args','--params-file',str(params),'-r','/planning_scene:=/monitored_planning_scene'],stdout=(out/'optimizer.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
def call(kind,path,q):
 c=n.create_client(kind,path);assert c.wait_for_service(timeout_sec=10),path;f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.done(),path;return f.result()
try:
 query=GetPlanningScene.Request();query.components.components=1023;call(GetPlanningScene,'/continuous/optimizer_scene_audit',query)
 evidence=[]
 for coordinate in [.1,.2]:
  req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
  for box in json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes']:
   co=CollisionObject();co.id=box['id'];co.header.frame_id='base_footprint';co.operation=co.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,box['size'])))];pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,box['center']);pose.orientation.w=1.;co.primitive_poses=[pose];req.scene.world.collision_objects.append(co)
  co=CollisionObject();co.id='continuous_audit_marker';co.header.frame_id='base_footprint';co.operation=co.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.01,.01,.01])];co.pose.position.x=coordinate;co.pose.orientation.w=1.;pose=Pose();pose.orientation.w=1.;co.primitive_poses=[pose];req.scene.world.collision_objects.append(co);assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
  deadline=time.monotonic()+5;found=False
  while time.monotonic()<deadline:
   result=call(GetPlanningScene,'/continuous/optimizer_scene_audit',query).scene;match=[x for x in result.world.collision_objects if x.id=='continuous_audit_marker'];found=bool(match and abs(match[0].pose.position.x-coordinate)<1e-6)
   if found:break
   time.sleep(.15)
  evidence.append({'coordinate':coordinate,'optimizer_marker_update_seen':found,'optimizer_world_ids':[x.id for x in result.world.collision_objects]});assert found,'optimizer did not receive actual central scene update'
 (out/'scene_monitor_result.json').write_text(json.dumps({'passed':True,'no_execution':True,'test':'actual separate PlanningSceneMonitor sees initial and updated geometry','evidence':evidence},indent=2));print('actual optimizer scene readback passed')
finally:
 os.killpg(p.pid,signal.SIGINT)
 try:p.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 n.destroy_node();rclpy.try_shutdown()
