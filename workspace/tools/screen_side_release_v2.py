#!/usr/bin/env python3
"""MoveIt-only placement IK/collision diagnosis. Never executes trajectories."""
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
ROOT=Path(__file__).resolve().parents[1];spec=json.load(open(ROOT/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][os.environ['KITCHEN_PROBE_CLASS']];OUT=Path(os.environ['PLACE_PROBE_OUTPUT']);rclpy.init();n=rclpy.create_node('side_release_diagnosis')
names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
initial=[-.376283635,-1.699537684,1.663024769,-3.105079749,-1.194512691,1.570796376]
pub=n.create_publisher(JointState,'/joint_states',10)
def joint():
 m=JointState();m.header.stamp=n.get_clock().now().to_msg();m.name=names+['finger_left_joint','finger_right_joint'];m.position=initial+[.025,.025];m.velocity=[0.]*8;pub.publish(m)
n.create_timer(.05,joint);tf=StaticTransformBroadcaster(n);m=TransformStamped();m.header.stamp=n.get_clock().now().to_msg();m.header.frame_id='map';m.child_frame_id='base_footprint';m.transform.translation.x=4.5;m.transform.translation.y=float(os.environ.get('SHORT_DOCK_Y','-3.18'));m.transform.rotation.z=-math.sqrt(.5);m.transform.rotation.w=math.sqrt(.5);tf.sendTransform(m)
def call(kind,name,request,timeout=10):
 c=n.create_client(kind,name)
 if not c.wait_for_service(timeout_sec=timeout):raise RuntimeError(name+' unavailable')
 f=c.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout)
 if not f.done():raise RuntimeError(name+' timeout')
 return f.result()
scene=json.loads((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
for b in scene['boxes']:
 o=CollisionObject();o.id=b['id'];o.header.frame_id='map';o.operation=CollisionObject.ADD;s=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,b['size'])));p=Pose();p.position.x,p.position.y,p.position.z=map(float,b['center']);p.orientation.w=1.;o.primitives=[s];o.primitive_poses=[p];req.scene.world.collision_objects.append(o)
a=AttachedCollisionObject();a.link_name='ur5e_tool0';a.touch_links=['finger_left','finger_right','ur5e_tool0','ur5e_flange'];a.object.id='target_payload';a.object.header.frame_id='ur5e_tool0';a.object.operation=CollisionObject.ADD;a.object.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[spec['height'],spec['radius']])];p=Pose();p.position.x=float(os.environ.get('SHORT_GRASP_HEIGHT','0'));p.position.z=.055;p.orientation.y=-math.sqrt(.5);p.orientation.w=math.sqrt(.5);a.object.primitive_poses=[p];req.scene.robot_state.attached_collision_objects=[a]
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

rng=random.Random(10752772);seeds=[initial,[-2.77,-2.17,-1.24,-2.87,-1.2,-1.57],[-2.8,-2.4,1.6,-2.3,-1.57,1.57],[0.,-1.4,-1.2,-2.1,1.57,0.]];results=[];done=False
for yaw in [-math.pi/2,-math.pi/2-.6,-math.pi/2+.6,math.pi/2,0.,math.pi]:
 orientation=[-math.sqrt(.5)*math.sin(yaw/2),math.sqrt(.5)*math.cos(yaw/2),math.sqrt(.5)*math.sin(yaw/2),math.sqrt(.5)*math.cos(yaw/2)]
 for x in [4.5,4.3,4.7]:
  for y in [-4.,-3.85,-4.15]:
   for seed in seeds:
    r=GetPositionIK.Request();r.ik_request.group_name='robot_arm';r.ik_request.ik_link_name='ur5e_tool0';r.ik_request.avoid_collisions=True;r.ik_request.timeout.nanosec=50000000;r.ik_request.robot_state.is_diff=True;r.ik_request.robot_state.joint_state.name=names;r.ik_request.robot_state.joint_state.position=seed;r.ik_request.pose_stamped.header.frame_id='map';p=r.ik_request.pose_stamped.pose;p.position.x=x-.055*math.cos(yaw);p.position.y=y-.055*math.sin(yaw);p.position.z=.385+spec['height']/2+float(os.environ.get('SHORT_GRASP_HEIGHT','0'));p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=orientation;result=call(GetPositionIK,'/compute_ik',r,timeout=3);row={'class':os.environ['KITCHEN_PROBE_CLASS'],'object_xy':[x,y],'yaw':yaw,'code':result.error_code.val}
    if result.error_code.val!=1:
     test=GetPositionIK.Request();test.ik_request=r.ik_request;test.ik_request.avoid_collisions=False;raw=call(GetPositionIK,'/compute_ik',test,timeout=3);row['unconstrained_code']=raw.error_code.val
     if raw.error_code.val==1:
      testv=GetStateValidity.Request();testv.robot_state=raw.solution;validation=call(GetStateValidity,'/check_state_validity',testv,timeout=3);row['contacts']=message_to_ordereddict(validation)['contacts']
    if result.error_code.val==1:
     row['solution']=message_to_ordereddict(result.solution);c=GetCartesianPath.Request();c.header.frame_id='map';c.start_state=result.solution;c.start_state.is_diff=True;c.group_name='robot_arm';c.link_name='ur5e_tool0';c.max_step=.005;c.avoid_collisions=True;c.max_velocity_scaling_factor=.10;c.max_acceleration_scaling_factor=.10;point=Pose();point.position.x=p.position.x;point.position.y=p.position.y;point.position.z=.80;point.orientation=p.orientation;c.waypoints=[point];path=call(GetCartesianPath,'/compute_cartesian_path',c,timeout=5);row['vertical_fraction']=path.fraction
     if path.fraction>.999:row['vertical_trajectory']=message_to_ordereddict(path.solution.joint_trajectory)
    results.append(row);(OUT/'placement_grid.json').write_text(json.dumps({'class':os.environ['KITCHEN_PROBE_CLASS'],'no_execution':True,'scope':'attached nominal full cylinder, unchanged container; candidate screening only, not complete release/retreat proof','rows':results},indent=2)+'\n')
print('IK',sum(v['code']==1 for v in results),'complete descent candidates',sum(v.get('vertical_fraction',0)>.999 for v in results),'/',len(results));n.destroy_node();rclpy.try_shutdown()
