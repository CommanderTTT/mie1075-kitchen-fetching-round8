#!/usr/bin/env python3
"""MoveIt-only placement IK/collision diagnosis. Never executes trajectories."""
import os,json,time,math,random
from pathlib import Path
import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped,Pose
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene,GetPositionIK,GetCartesianPath,GetStateValidity,GetMotionPlan,GetPositionFK
from moveit_msgs.msg import RobotState,Constraints,JointConstraint
from geometry_msgs.msg import PoseStamped
from copy import deepcopy
from scipy.spatial.transform import Rotation
from moveit_msgs.msg import CollisionObject,AttachedCollisionObject,AllowedCollisionEntry,PlanningSceneComponents
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.convert import message_to_ordereddict
ROOT=Path(__file__).resolve().parents[1];OUT=Path(os.environ['PLACE_PROBE_OUTPUT']).resolve();assert OUT.is_relative_to(ROOT);rclpy.init();n=rclpy.create_node('stage3_place_probe')
names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
jaw_start=json.loads(os.environ.get('PLACE_PROBE_JAWS','[0.025,0.025]'));opening=float(os.environ.get('PLACE_PROBE_OPEN','0.04'));assert len(jaw_start)==2 and all(-.01<=x<=.06 for x in jaw_start) and 0<=opening<=.06
initial=json.loads(os.environ.get("PLACE_PROBE_INITIAL", "[-0.376283635,-1.699537684,1.663024769,-3.105079749,-1.194512691,1.570796376]"));assert len(initial)==6
pub=n.create_publisher(JointState,'/joint_states',10)
def joint():
 m=JointState();m.header.stamp=n.get_clock().now().to_msg();m.name=names+['finger_left_joint','finger_right_joint'];m.position=initial+jaw_start;m.velocity=[0.]*8;pub.publish(m)
n.create_timer(.05,joint);tf=StaticTransformBroadcaster(n);m=TransformStamped();m.header.stamp=n.get_clock().now().to_msg();m.header.frame_id='map';m.child_frame_id='base_footprint';base=json.loads(os.environ.get('PLACE_PROBE_BASE','[4.5,-3.18,-1.5707963267948966]'));m.transform.translation.x=base[0];m.transform.translation.y=base[1];m.transform.rotation.z=math.sin(base[2]/2);m.transform.rotation.w=math.cos(base[2]/2);tf.sendTransform(m)
def call(kind,name,request,timeout=10):
 c=n.create_client(kind,name)
 if not c.wait_for_service(timeout_sec=timeout):raise RuntimeError(name+' unavailable')
 f=c.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout)
 if not f.done():raise RuntimeError(name+' timeout')
 return f.result()
scene=json.loads((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text());req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
for b in scene['boxes']:
 o=CollisionObject();o.id=b['id'];o.header.frame_id='map';o.operation=CollisionObject.ADD;s=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,b['size'])));p=Pose();p.position.x,p.position.y,p.position.z=map(float,b['center']);p.orientation.w=1.;o.primitives=[s];o.primitive_poses=[p];req.scene.world.collision_objects.append(o)
a=AttachedCollisionObject();a.link_name='ur5e_tool0';a.touch_links=['finger_left','finger_right','ur5e_tool0','ur5e_flange','ur5e_wrist_3_link'];a.object.id='target_payload';a.object.header.frame_id='ur5e_tool0';a.object.operation=CollisionObject.ADD;a.object.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.4,.03])];p=Pose();p.position.x=float(os.environ.get('PLACE_PROBE_HEIGHT','0.0'));p.position.z=float(os.environ.get('PLACE_PROBE_DEPTH','0.03'));p.position.y=(jaw_start[0]-jaw_start[1])/2;p.orientation.y=math.sqrt(.5);p.orientation.w=math.sqrt(.5);a.object.primitive_poses=[p];req.scene.robot_state.attached_collision_objects=[a]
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
# Optional C++ BT preflight test. This tree contains no motion/execution nodes.
if os.environ.get('PLACE_PROBE_CPP')=='1':
 import subprocess,signal
 from rclpy.action import ActionClient
 from pick_place_orchestrator.action import PickPlaceMission
 process=subprocess.Popen(['ros2','launch','pick_place_orchestrator','stage3_orchestrator.launch.py','tree:='+os.environ.get('PLACE_CPP_TREE','stage3_place_plan.xml')],stdout=(OUT/'cpp_startup.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
 try:
  client=ActionClient(n,PickPlaceMission,'/pick_place_mission')
  if not client.wait_for_server(timeout_sec=15):raise RuntimeError('plan-only server unavailable')
  goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='map';goal.pick_pose.pose.orientation.w=1.;goal.place_pose.header.frame_id='map';goal.place_pose.pose.position.x=4.5;goal.place_pose.pose.position.y=-4.;goal.place_pose.pose.position.z=.58;goal.place_pose.pose.orientation.w=1.
  future=client.send_goal_async(goal);rclpy.spin_until_future_complete(n,future,timeout_sec=5);handle=future.result();result=handle.get_result_async();rclpy.spin_until_future_complete(n,result,timeout_sec=45)
  if not result.done():raise RuntimeError('plan-only result timeout')
  (OUT/'cpp_result.json').write_text(json.dumps(message_to_ordereddict(result.result()),indent=2))
 finally:
  os.killpg(process.pid,signal.SIGINT)
  try:process.wait(timeout=4)
  except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=2)
 n.destroy_node();rclpy.try_shutdown();raise SystemExit(0)
# No execution client exists in this program. Every Cartesian request checks collisions.
def state(q,fingers=None):
 if fingers is None:fingers=jaw_start
 s=RobotState();s.is_diff=True;s.joint_state.name=names+['finger_left_joint','finger_right_joint'];s.joint_state.position=list(q)+list(fingers);return s
def valid(s):
 q=GetStateValidity.Request();q.robot_state=s;q.group_name='';return call(GetStateValidity,'/check_state_validity',q)
def plan(start,goal):
 q=GetMotionPlan.Request();r=q.motion_plan_request;r.group_name='robot_arm';r.start_state=start;r.pipeline_id='pilz_industrial_motion_planner';r.planner_id='PTP';r.allowed_planning_time=3.;r.max_velocity_scaling_factor=.15;r.max_acceleration_scaling_factor=.1;c=Constraints()
 for name,value in zip(names,goal):c.joint_constraints.append(JointConstraint(joint_name=name,position=value,tolerance_above=.0001,tolerance_below=.0001,weight=1.))
 r.goal_constraints=[c];a=call(GetMotionPlan,'/plan_kinematic_path',q,timeout=8).motion_plan_response
 if a.error_code.val!=1:
  r.pipeline_id='ompl';r.planner_id='RRTConnectkConfigDefault';r.allowed_planning_time=3.
  a=call(GetMotionPlan,'/plan_kinematic_path',q,timeout=8).motion_plan_response
 return a

def cart(start,pose):
 c=GetCartesianPath.Request();c.header.frame_id='map';c.start_state=start;c.start_state.is_diff=True;c.group_name='robot_arm';c.link_name='ur5e_tool0';c.max_step=.005;c.avoid_collisions=True;c.max_velocity_scaling_factor=.1;c.max_acceleration_scaling_factor=.1;c.waypoints=[pose];return call(GetCartesianPath,'/compute_cartesian_path',c,timeout=5)
def endstate(start,trajectory):
 s=deepcopy(start);js=s.joint_state;values=dict(zip(js.name,js.position));values.update(zip(trajectory.joint_names,trajectory.points[-1].positions));js.name=list(values);js.position=list(values.values());js.velocity=[];js.effort=[];s.is_diff=True;return s
def save():
 (OUT/'results.json').write_text(json.dumps({'base_map':base,'no_execution':True,'candidates':results,'jaw_start':jaw_start,'opening':opening,'payload_y_from_finger_geometry':(jaw_start[0]-jaw_start[1])/2,'complete':complete},indent=2))

if os.environ.get('PLACE_LINEAR_CARTESIAN'):
 from moveit_msgs.msg import PositionConstraint,OrientationConstraint,BoundingVolume
 xyz=json.loads(os.environ['PLACE_LINEAR_CARTESIAN']);q=GetMotionPlan.Request();r=q.motion_plan_request;r.group_name='robot_arm';r.start_state=state(initial);r.pipeline_id='pilz_industrial_motion_planner';r.planner_id='LIN';r.allowed_planning_time=3.;r.max_velocity_scaling_factor=.10;r.max_acceleration_scaling_factor=.10
 c=Constraints();pc=PositionConstraint();pc.header.frame_id='base_footprint';pc.link_name='ur5e_tool0';p=Pose();p.position.x,p.position.y,p.position.z=xyz;p.orientation.w=1.;pc.constraint_region.primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[.0001])];pc.constraint_region.primitive_poses=[p];pc.weight=1.;oc=OrientationConstraint();oc.header.frame_id='base_footprint';oc.link_name='ur5e_tool0';oc.orientation.y=math.sqrt(.5);oc.orientation.w=math.sqrt(.5);oc.absolute_x_axis_tolerance=oc.absolute_y_axis_tolerance=oc.absolute_z_axis_tolerance=.0001;oc.weight=1.;c.position_constraints=[pc];c.orientation_constraints=[oc]
 if os.environ.get('PLACE_LINEAR_JOINT_TARGET'):
  c=Constraints()
  for name,value in zip(names,json.loads(os.environ['PLACE_LINEAR_JOINT_TARGET'])):c.joint_constraints.append(JointConstraint(joint_name=name,position=value,tolerance_above=.0001,tolerance_below=.0001,weight=1.))
 r.goal_constraints=[c];result=call(GetMotionPlan,'/plan_kinematic_path',q).motion_plan_response;(OUT/'linear_result.json').write_text(json.dumps(message_to_ordereddict(result),indent=2));print('LIN code',result.error_code.val,'points',len(result.trajectory.joint_trajectory.points));n.destroy_node();rclpy.try_shutdown();raise SystemExit(0)
rng=random.Random(1075);seeds=[initial,[-.2,-1.8,-1.3,-.1,-1.4,1.57],[-3.,-2.3,-1.1,3.4,-1.4,-1.57]]+[[rng.uniform(-3.1,3.1),rng.uniform(-3,-.2),rng.uniform(-2.8,2.8),rng.uniform(-4,1),rng.uniform(-2.5,2.5),rng.uniform(-3,3)] for _ in range(12)]
results=[];complete=None
for delta in json.loads(os.environ.get('PLACE_PROBE_YAWS','[0.0]')):
 orientation=(Rotation.from_euler('z',delta)*Rotation.from_quat([.5,.5,-.5,.5])).as_quat()
 for index,seed in enumerate(seeds[:int(os.environ.get('PLACE_PROBE_SEEDS','1'))]):
  r=GetPositionIK.Request();r.ik_request.group_name='robot_arm';r.ik_request.ik_link_name='ur5e_tool0';r.ik_request.avoid_collisions=True;r.ik_request.timeout.nanosec=100000000;r.ik_request.robot_state=state(seed);r.ik_request.pose_stamped.header.frame_id='map';p=r.ik_request.pose_stamped.pose;p.position.x=4.5;p.position.y=-4.;p.position.z=.585;p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,orientation)
  answer=call(GetPositionIK,'/compute_ik',r,timeout=3);row={'yaw_delta':delta,'seed':index,'ik_code':answer.error_code.val};results.append(row)
  if answer.error_code.val!=1:continue
  release=answer.solution;row['release_state']=message_to_ordereddict(release)
  for height in json.loads(os.environ.get('PLACE_PROBE_HEIGHTS','[0.85]')):
   above=deepcopy(p);above.position.z=height;up=cart(release,above);entry={'height':height,'reverse_fraction':up.fraction};row.setdefault('paths',[]).append(entry)
   if up.fraction<.999:continue
   high=endstate(release,up.solution.joint_trajectory);down=cart(high,p);entry['descent_fraction']=down.fraction
   if down.fraction<.999:continue
   qhigh=dict(zip(high.joint_state.name,high.joint_state.position));transfer=plan(state(initial),[qhigh[x] for x in names]);entry['transfer_code']=transfer.error_code.val
   if transfer.error_code.val!=1:continue
   # Opening occurs while existing attached-object finger touch rules still apply.
   release=endstate(high,down.solution.joint_trajectory);opening_ok=True
   for alpha in np.linspace(0,1,11):
    s=deepcopy(release)
    for finger in ['finger_left_joint','finger_right_joint']:
     k=s.joint_state.name.index(finger);s.joint_state.position[k]=(1-alpha)*s.joint_state.position[k]+alpha*opening
    if not valid(s).valid:opening_ok=False;break
   entry['opening_valid']=opening_ok
   if not opening_ok:continue
   opened=s
   # Place the collision representation at its actual FK pose, never a simulation teleport.
   f=GetPositionFK.Request();f.header.frame_id='map';f.fk_link_names=['ur5e_tool0'];f.robot_state=opened;fk=call(GetPositionFK,'/compute_fk',f);tool=fk.pose_stamped[0].pose;rot=Rotation.from_quat([tool.orientation.x,tool.orientation.y,tool.orientation.z,tool.orientation.w]);center=np.array([tool.position.x,tool.position.y,tool.position.z])+rot.apply([0,(jaw_start[0]-jaw_start[1])/2,.03]);oq=(rot*Rotation.from_euler('y',math.pi/2)).as_quat()
   req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True;removed=AttachedCollisionObject();removed.link_name='ur5e_tool0';removed.object.id='target_payload';removed.object.operation=CollisionObject.REMOVE;req.scene.robot_state.attached_collision_objects=[removed]
   o=CollisionObject();o.id='target_payload';o.header.frame_id='map';o.operation=CollisionObject.ADD;o.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.4,.03])];op=Pose();op.position.x,op.position.y,op.position.z=map(float,center);op.orientation.x,op.orientation.y,op.orientation.z,op.orientation.w=map(float,oq);o.primitive_poses=[op];req.scene.world.collision_objects=[o];assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
   opened.attached_collision_objects=[];opened.is_diff=True
   v=valid(opened);entry['released_state_valid']=v.valid;entry['released_contacts']=message_to_ordereddict(v)['contacts'];entry['fk_frame']=fk.pose_stamped[0].header.frame_id;entry['fk_code']=fk.error_code.val;entry['released_center']=center.tolist();entry['opened_state']=message_to_ordereddict(opened)
   retreat=cart(opened,above);entry['retreat_fraction']=retreat.fraction
   if retreat.fraction>.999:
    ret=endstate(opened,retreat.solution.joint_trajectory);stow=plan(ret,[0.,-1.5708,1.5708,0.,0.,0.]);entry['stow_code']=stow.error_code.val
    if entry['released_state_valid'] and stow.error_code.val==1:
     complete={'release_pose':message_to_ordereddict(p),'above_pose':message_to_ordereddict(above),'approach':message_to_ordereddict(transfer.trajectory),'descent':message_to_ordereddict(down.solution),'retreat':message_to_ordereddict(retreat.solution),'stow':message_to_ordereddict(stow.trajectory),'released_payload_center':center.tolist(),'released_payload_quaternion':oq.tolist(),'opening_samples':11,'all_collision_checked':True};save();break
   # Restore the same attached representation for another candidate, not simulator state.
   save();reset=ApplyPlanningScene.Request();reset.scene.is_diff=True;reset.scene.robot_state.is_diff=True;gone=CollisionObject();gone.id='target_payload';gone.operation=CollisionObject.REMOVE;reset.scene.world.collision_objects=[gone];assert call(ApplyPlanningScene,'/apply_planning_scene',reset).success
   reset.scene.world.collision_objects=[];reset.scene.robot_state.attached_collision_objects=[a];assert call(ApplyPlanningScene,'/apply_planning_scene',reset).success
  save()
  if complete:break
 if complete:break
save();print('COMPLETE_PATH',bool(complete),'candidates',len(results),flush=True);n.destroy_node();rclpy.try_shutdown()
