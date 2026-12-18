#!/usr/bin/env python3
"""No-motion server-reuse rejection probe, not a manipulation trial."""
import os,time,json
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from rosgraph_msgs.msg import Clock
from gz.transport13 import Node as GzNode
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean
from stage3_durable_evidence import atomic_json
rclpy.init();n=rclpy.create_node('stage4_reset_qualification',parameter_overrides=[Parameter('use_sim_time',value=True)]);out=Path(os.environ['GRASP_EVIDENCE']);samples=[];n.create_subscription(Clock,'/clock',lambda m:samples.append([time.monotonic(),m.clock.sec+m.clock.nanosec*1e-9]),10);apply=n.create_client(ApplyPlanningScene,'/apply_planning_scene');scene=n.create_client(GetPlanningScene,'/get_planning_scene');start=time.monotonic();result={'no_motion_commands':True,'formal_server_reuse_qualified':False};marker='stage4_reset_qualification_marker'
def call(client,req):
 f=client.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=8);assert f.done() and f.result() is not None;return f.result()
def names():
 req=GetPlanningScene.Request();req.components.components=1023;r=call(scene,req);return [x.id for x in r.scene.world.collision_objects]
def put(operation):
 obj=CollisionObject();obj.id=marker;obj.header.frame_id='base_link';obj.operation=operation
 if operation==CollisionObject.ADD:
  obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.1,.1,.1])];p=Pose();p.position.x=p.position.y=p.position.z=100.;p.orientation.w=1.;obj.primitive_poses=[p]
 req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.world.collision_objects=[obj];assert call(apply,req).success
try:
 assert apply.wait_for_service(timeout_sec=35) and scene.wait_for_service(timeout_sec=10)
 while (not samples or samples[-1][1]<12) and time.monotonic()-start<45:rclpy.spin_once(n,timeout_sec=.05)
 initial=names();assert marker not in initial;put(CollisionObject.ADD);before=names();assert marker in before;sim_before=samples[-1][1];gz=GzNode();req=WorldControl();req.reset.all=True;ok,reply=gz.request('/world/simple_maze/control',req,WorldControl,Boolean,5000)
 t=time.monotonic()
 while time.monotonic()-t<5:rclpy.spin_once(n,timeout_sec=.05)
 after=names();result.update(reset_service_success=bool(ok and reply and reply.data),sim_before=sim_before,sim_after=samples[-1][1],scene_names_before=before,scene_names_after=after,marker_remains_after_gazebo_reset=marker in after,conclusion='Gazebo world reset does not reset the ROS MoveIt world scene; complete independent-trial reset is not established. Keep fresh servers.',other_reset_gates='Robot/object velocities, AMCL/costmaps, TF, controller/mission state and evidence counters not certified by this one failing gate.')
 if marker in after:put(CollisionObject.REMOVE)
finally:
 atomic_json(out/'reset_probe.json',result);atomic_json(out/'outcome.json',{'goal_sent':False,'reset_qualification_only':True});n.destroy_node();rclpy.try_shutdown()
