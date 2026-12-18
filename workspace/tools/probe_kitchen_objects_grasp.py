#!/usr/bin/env python3
"""MoveIt-only two-object approach and nominal lift diagnosis. Never executes trajectories."""
import os,json,time,math,random
from pathlib import Path
import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped,Pose
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene,GetPositionIK,GetCartesianPath,GetStateValidity
from moveit_msgs.msg import CollisionObject,AttachedCollisionObject,AllowedCollisionEntry,PlanningSceneComponents
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.convert import message_to_ordereddict
ROOT=Path(__file__).resolve().parents[1];spec=json.load(open(ROOT/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][os.environ['KITCHEN_PROBE_CLASS']];OUT=Path(os.environ['PLACE_PROBE_OUTPUT']);rclpy.init();n=rclpy.create_node('stage3_place_probe')
names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
initial=[-.376283635,-1.699537684,1.663024769,-3.105079749,-1.194512691,1.570796376]
pub=n.create_publisher(JointState,'/joint_states',10)
def joint():
 m=JointState();m.header.stamp=n.get_clock().now().to_msg();m.name=names+['finger_left_joint','finger_right_joint'];m.position=initial+[.04,.04];m.velocity=[0.]*8;pub.publish(m)
n.create_timer(.05,joint);tf=StaticTransformBroadcaster(n);m=TransformStamped();m.header.stamp=n.get_clock().now().to_msg();m.header.frame_id='map';m.child_frame_id='base_footprint';m.transform.translation.x=4.5;m.transform.translation.y=3.18;m.transform.rotation.z=math.sqrt(.5);m.transform.rotation.w=math.sqrt(.5);tf.sendTransform(m)
def call(kind,name,request,timeout=10):
 c=n.create_client(kind,name)
 if not c.wait_for_service(timeout_sec=timeout):raise RuntimeError(name+' unavailable')
 f=c.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout)
 if not f.done():raise RuntimeError(name+' timeout')
 return f.result()
scene=json.loads((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
for b in scene['boxes']:
 o=CollisionObject();o.id=b['id'];o.header.frame_id='map';o.operation=CollisionObject.ADD;s=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,b['size'])));p=Pose();p.position.x,p.position.y,p.position.z=map(float,b['center']);p.orientation.w=1.;o.primitives=[s];o.primitive_poses=[p];req.scene.world.collision_objects.append(o)
a=AttachedCollisionObject();a.link_name='ur5e_tool0';a.touch_links=['finger_left','finger_right'];a.object.id='target_payload';a.object.header.frame_id='ur5e_tool0';a.object.operation=CollisionObject.ADD;a.object.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[spec['height'],spec['radius']])];p=Pose();p.position.z=.055;p.orientation.y=math.sqrt(.5);p.orientation.w=math.sqrt(.5);a.object.primitive_poses=[p];
obj=CollisionObject();obj.id='target_payload';obj.header.frame_id='map';obj.operation=CollisionObject.ADD;obj.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[spec['height'],spec['radius']])];p=Pose();p.position.x=4.4;p.position.y=4.;p.position.z=.6+spec['height']/2;p.orientation.w=1.;obj.primitive_poses=[p];req.scene.world.collision_objects.append(obj)
other_spec=next(v for k,v in json.load(open(ROOT/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'].items() if k!=os.environ['KITCHEN_PROBE_CLASS']);other=CollisionObject();other.id='other_object_envelope';other.header.frame_id='map';other.operation=CollisionObject.ADD;other.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[other_spec['height'],other_spec['radius']])];other_pose=Pose();other_pose.position.x=4.6;other_pose.position.y=4.;other_pose.position.z=.6+other_spec['height']/2;other_pose.orientation.w=1.;other.primitive_poses=[other_pose];req.scene.world.collision_objects.append(other)
for _ in range(20):rclpy.spin_once(n,timeout_sec=.05)
assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
q=GetPlanningScene.Request();q.components.components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX;matrix=call(GetPlanningScene,'/get_planning_scene',q).scene.allowed_collision_matrix
for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
 if name not in matrix.entry_names:
  matrix.entry_names.append(name)
  for row in matrix.entry_values:row.enabled.append(False)
  matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
f=matrix.entry_names.index('kitchen_floor')
for name in ['left_wheel_link','right_wheel_link']:
 i=matrix.entry_names.index(name);matrix.entry_values[f].enabled[i]=True;matrix.entry_values[i].enabled[f]=True
r=ApplyPlanningScene.Request();r.scene.is_diff=True;r.scene.robot_state.is_diff=True;r.scene.allowed_collision_matrix=matrix;assert call(ApplyPlanningScene,'/apply_planning_scene',r).success

rng=random.Random(10752771);seeds=[initial]+[[rng.uniform(-3.1,3.1),rng.uniform(-3.,-.2),rng.uniform(-2.8,2.8),rng.uniform(-4.,.5),rng.choice([-1,1])*rng.uniform(.4,2.),rng.uniform(-3.,3.)] for _ in range(11)];results=[]
for height in [0.,.01,.02,.025]:
 yaw=math.atan2(4.-3.18,4.4-4.5);orientation=[-math.sqrt(.5)*math.sin(yaw/2),math.sqrt(.5)*math.cos(yaw/2),math.sqrt(.5)*math.sin(yaw/2),math.sqrt(.5)*math.cos(yaw/2)]
 for index,seed in enumerate(seeds):
  r=GetPositionIK.Request();r.ik_request.group_name='robot_arm';r.ik_request.ik_link_name='ur5e_tool0';r.ik_request.avoid_collisions=True;r.ik_request.timeout.nanosec=100000000;r.ik_request.robot_state.is_diff=True;r.ik_request.robot_state.joint_state.name=names;r.ik_request.robot_state.joint_state.position=seed;r.ik_request.pose_stamped.header.frame_id='map';p=r.ik_request.pose_stamped.pose;p.position.x=4.4-.055*math.cos(yaw);p.position.y=4.-.055*math.sin(yaw);p.position.z=.6+spec['height']/2+height;p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=orientation
  result=call(GetPositionIK,'/compute_ik',r,timeout=3);row={'class':os.environ['KITCHEN_PROBE_CLASS'],'height_offset_m':height,'seed':index,'code':result.error_code.val}
  if result.error_code.val==1:
   row['solution']=message_to_ordereddict(result.solution);c=GetCartesianPath.Request();c.header.frame_id='map';c.start_state=result.solution;c.start_state.is_diff=True;c.group_name='robot_arm';c.link_name='ur5e_tool0';c.max_step=.005;c.avoid_collisions=True;c.max_velocity_scaling_factor=.10;c.max_acceleration_scaling_factor=.10;waypoint=Pose();waypoint.position.x=4.4-.20*math.cos(yaw);waypoint.position.y=4.-.20*math.sin(yaw);waypoint.position.z=p.position.z;waypoint.orientation=p.orientation;c.waypoints=[waypoint];path=call(GetCartesianPath,'/compute_cartesian_path',c,timeout=5);row['reverse_approach_fraction']=path.fraction
   if path.fraction>.999:
    row['approach_trajectory']=message_to_ordereddict(path.solution.joint_trajectory)
    held=AttachedCollisionObject();held.link_name='ur5e_tool0';held.touch_links=['finger_left','finger_right','ur5e_tool0','ur5e_flange'];held.object.id='target_payload';held.object.header.frame_id='ur5e_tool0';held.object.operation=CollisionObject.ADD;held.object.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[spec['height'],spec['radius']])];rel=Pose();rel.position.x=height;rel.position.z=.055;rel.orientation.y=math.sqrt(.5);rel.orientation.w=math.sqrt(.5);held.object.primitive_poses=[rel]
    diff=ApplyPlanningScene.Request();diff.scene.is_diff=True;diff.scene.robot_state.is_diff=True;remove=CollisionObject();remove.id='target_payload';remove.operation=CollisionObject.REMOVE;diff.scene.robot_state.attached_collision_objects=[held];assert call(ApplyPlanningScene,'/apply_planning_scene',diff).success
    c.start_state=result.solution;c.start_state.is_diff=True;c.start_state.attached_collision_objects=[held];waypoint=Pose();waypoint.position.x=p.position.x;waypoint.position.y=p.position.y;waypoint.position.z=p.position.z+.15;waypoint.orientation=p.orientation;c.waypoints=[waypoint];lift=call(GetCartesianPath,'/compute_cartesian_path',c,timeout=5);row['nominal_attached_lift_fraction']=lift.fraction
    if lift.fraction>.999:row['nominal_attached_lift_trajectory']=message_to_ordereddict(lift.solution.joint_trajectory)
    restore=ApplyPlanningScene.Request();restore.scene.is_diff=True;restore.scene.robot_state.is_diff=True;held.object.operation=CollisionObject.REMOVE;restore.scene.robot_state.attached_collision_objects=[held];restore.scene.world.collision_objects=[obj];assert call(ApplyPlanningScene,'/apply_planning_scene',restore).success
  results.append(row)
(OUT/'results.json').write_text(json.dumps({'class':os.environ['KITCHEN_PROBE_CLASS'],'scope':'two full bounding cylinders, open fingers40mm/joint,5mm Cartesian steps, nominal attached lift; no transport/release or physical retention proof; no execution','target_support_m':.6,'trials':results},indent=2));print('IK',sum(r['code']==1 for r in results),'full reverse approach',sum(r.get('reverse_approach_fraction',0)>.999 for r in results),'of',len(results));n.destroy_node();rclpy.try_shutdown()
