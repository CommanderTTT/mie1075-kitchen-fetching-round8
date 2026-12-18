#!/usr/bin/env python3
"""Offline held-shape falsification of fixed preplace and complete C++ PlanPlace.
No Gazebo and no trajectory execution. Truth never enters runtime control.
"""
import json,os,math,subprocess,signal,time
from pathlib import Path
from copy import deepcopy
import numpy as np
import rclpy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose,TransformStamped
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.msg import RobotState,CollisionObject,AttachedCollisionObject,AllowedCollisionEntry,Constraints,JointConstraint
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene,GetMotionPlan,GetStateValidity,GetCartesianPath,GetPositionFK,GetPositionIK
from moveit_msgs.msg import DisplayTrajectory
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path(__file__).resolve().parents[1];D=R/'docs/verification/stage4/overnight_reliability_speed';O=Path(os.environ['PLACE_PROBE_OUTPUT']);g=json.load(open(D/'T14_retained_geometry.json'));actual_base=np.array(g['actual_body_world_matrix']);estimate=np.array(g['runtime_estimated_body_map_matrix']);actual_local=np.array(g['object_pose_tool_matrix']);mode=os.environ.get('OVERNIGHT_GEOMETRY_MODE','actual');assert mode in ['actual','nominal'];local=actual_local.copy()
if mode=='nominal':local[:3,:3]=Rotation.from_euler('y',math.pi/2).as_matrix();local[:3,3]=g['nominal_center_tool']
names=list(g['initial_arm_actual']);initial=list(g['initial_arm_actual'].values())+g['fingers_actual_m'];allnames=names+['finger_left_joint','finger_right_joint'];qhigh=[-.37628363501215895,-1.6966221825991765,1.6094142998203855,-3.0543847812212093,-1.194512690987841,1.570796376];rclpy.init();n=rclpy.create_node('overnight_recorded_shape_offline');pub=n.create_publisher(JointState,'/joint_states',10)
def publish():
 j=JointState();j.header.stamp=n.get_clock().now().to_msg();j.name=allnames;j.position=initial;j.velocity=[0.]*8;pub.publish(j)
n.create_timer(.03,publish)
def pose(m):
 p=Pose();p.position.x,p.position.y,p.position.z=map(float,m[:3,3]);v=Rotation.from_matrix(m[:3,:3]).as_quat();p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,v);return p
br=StaticTransformBroadcaster(n);t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_footprint';p=pose(estimate);t.transform.translation.x=p.position.x;t.transform.translation.y=p.position.y;t.transform.translation.z=p.position.z;t.transform.rotation=p.orientation;br.sendTransform(t)
def call(typ,path,req,timeout=15):
 c=n.create_client(typ,path);assert c.wait_for_service(timeout_sec=timeout);f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout);assert f.done(),path;return f.result()
for _ in range(20):rclpy.spin_once(n,timeout_sec=.05)
query=GetPlanningScene.Request();query.components.components=1023;matrix=call(GetPlanningScene,'/get_planning_scene',query).scene.allowed_collision_matrix
for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
 if name not in matrix.entry_names:
  matrix.entry_names.append(name)
  for x in matrix.entry_values:x.enabled.append(False)
  matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
floor=matrix.entry_names.index('kitchen_floor')
for name in ['left_wheel_link','right_wheel_link']:
 i=matrix.entry_names.index(name);matrix.entry_values[i].enabled[floor]=True;matrix.entry_values[floor].enabled[i]=True
req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True;req.scene.allowed_collision_matrix=matrix
# Actual static world expressed in physical base frame; target conversion still
# uses the recorded runtime map estimate, retaining its localization error.
for b in json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes']:
 w=np.eye(4);w[:3,3]=b['center'];co=CollisionObject();co.id=b['id'];co.header.frame_id='base_footprint';co.operation=co.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,b['size'])))];co.primitive_poses=[pose(np.linalg.inv(actual_base)@w)];req.scene.world.collision_objects.append(co)
a=AttachedCollisionObject();a.link_name='ur5e_tool0';a.touch_links=['finger_left','finger_right','ur5e_tool0','ur5e_flange'];a.object.id='target_payload';a.object.header.frame_id='ur5e_tool0';a.object.operation=a.object.ADD;a.object.pose=pose(local);a.object.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.4,.03])];identity=Pose();identity.orientation.w=1.;a.object.primitive_poses=[identity];req.scene.robot_state.attached_collision_objects=[a];req.scene.robot_state.joint_state.name=allnames;req.scene.robot_state.joint_state.position=initial;assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
state=deepcopy(req.scene.robot_state)
def valid(st):
 q=GetStateValidity.Request();q.robot_state=st;r=call(GetStateValidity,'/check_state_validity',q);return {'valid':r.valid,'contacts':[{'pair':[c.contact_body_1,c.contact_body_2],'penetration_m':c.depth} for c in r.contacts]}
result={'mode':mode,'source':str(D/'T14_retained_geometry.json'),'evaluation_only':True,'runtime_truth_control':False,'initial':valid(state)};target=deepcopy(state);target.joint_state.position=qhigh+g['fingers_actual_m'];result['preplace_endpoint']=valid(target)
if result['initial']['valid'] and result['preplace_endpoint']['valid']:
 q=GetMotionPlan.Request();m=q.motion_plan_request;m.group_name='robot_arm';m.start_state=state;m.pipeline_id='pilz_industrial_motion_planner';m.planner_id='PTP';m.allowed_planning_time=3.;m.max_velocity_scaling_factor=.05;m.max_acceleration_scaling_factor=.05;c=Constraints()
 for name,value in zip(names,qhigh):c.joint_constraints.append(JointConstraint(joint_name=name,position=value,tolerance_above=.0001,tolerance_below=.0001,weight=1.))
 m.goal_constraints=[c];answer=call(GetMotionPlan,'/plan_kinematic_path',q).motion_plan_response;result['preplace_plan_code']=answer.error_code.val;result['trajectory']=message_to_ordereddict(answer.trajectory);result['invalid_states']=[];previous=np.array(initial[:6])
 for i,pt in enumerate(answer.trajectory.joint_trajectory.points):
  goal=np.array(pt.positions);steps=max(1,math.ceil(np.max(np.abs(goal-previous))/.01))
  for k in range(steps+1):
   st=deepcopy(state);st.joint_state.position=list(previous+(goal-previous)*k/steps)+g['fingers_actual_m'];v=valid(st)
   if not v['valid']:result['invalid_states'].append({'point':i,'sample':k,**v})
  previous=goal
 if answer.error_code.val==1 and not result['invalid_states']:
  initial[:6]=qhigh;state=target;up=ApplyPlanningScene.Request();up.scene.is_diff=True;up.scene.robot_state=target;assert call(ApplyPlanningScene,'/apply_planning_scene',up).success
  for _ in range(20):rclpy.spin_once(n,timeout_sec=.05)
  displays=[];n.create_subscription(DisplayTrajectory,'/display_planned_path',lambda m:displays.append(deepcopy(m)),10)
  from rclpy.action import ActionClient
  from pick_place_orchestrator.action import PickPlaceMission
  proc=subprocess.Popen(['ros2','launch','pick_place_orchestrator','stage3_orchestrator.launch.py','tree:=overnight_h12_place_plan.xml'],stdout=(O/'cpp_startup.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
  try:
   client=ActionClient(n,PickPlaceMission,'/pick_place_mission');assert client.wait_for_server(timeout_sec=15);goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='map';goal.pick_pose.pose.orientation.w=1.;goal.place_pose.header.frame_id='map';goal.place_pose.pose.position.x=4.5;goal.place_pose.pose.position.y=-4.;goal.place_pose.pose.position.z=.58;goal.place_pose.pose.orientation.w=1.;f=client.send_goal_async(goal);rclpy.spin_until_future_complete(n,f,timeout_sec=5);handle=f.result();f=handle.get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=50);assert f.done();result['complete_cpp_preflight']=message_to_ordereddict(f.result())
  finally:
   os.killpg(proc.pid,signal.SIGINT)
   try:proc.wait(timeout=4)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=2)
(O/'retained_path_checkpoint.json').write_text(json.dumps({k:v for k,v in result.items() if k!='trajectory'},indent=2,default=list)+'\n')
if mode=='nominal' and result.get('complete_cpp_preflight',{}).get('result',{}).get('success'):
 for _ in range(8):rclpy.spin_once(n,timeout_sec=.05)
 result['display_count']=len(displays)
 if displays:
  selected=displays[-1];(O/'nominal_selected_display.json').write_text(json.dumps(message_to_ordereddict(selected),indent=2)+'\n');jt=selected.trajectory[-1].joint_trajectory;positions=dict(zip(allnames,initial));positions.update(zip(jt.joint_names,jt.points[-1].positions));high=deepcopy(state);high.joint_state.position=[positions[k] for k in allnames]
  # Reproduce nominal Cartesian descent with collision checking still ON.
  fk=GetPositionFK.Request();fk.header.frame_id='base_footprint';fk.fk_link_names=['ur5e_tool0'];fk.robot_state=state;orientation=call(GetPositionFK,'/compute_fk',fk).pose_stamped[0].pose.orientation
  goal=Pose();v=np.linalg.inv(estimate)@np.array([4.5,-4.,.585+.12,1.]);goal.position.x,goal.position.y,goal.position.z=map(float,v[:3]);goal.orientation=orientation
  cart=GetCartesianPath.Request();cart.header.frame_id='base_footprint';cart.start_state=high;cart.group_name='robot_arm';cart.link_name='ur5e_tool0';cart.max_step=.005;cart.avoid_collisions=True;cart.waypoints=[goal];cart.max_velocity_scaling_factor=.05;cart.max_acceleration_scaling_factor=.05;desc=call(GetCartesianPath,'/compute_cartesian_path',cart);result['nominal_descent_fraction']=desc.fraction;result['nominal_descent_code']=desc.error_code.val
  # Independently replace ONLY payload pose by its recorded physical pose.
  actual=deepcopy(a);actual.object.pose=pose(actual_local);q=ApplyPlanningScene.Request();q.scene.is_diff=True;q.scene.robot_state.is_diff=True;q.scene.robot_state.attached_collision_objects=[actual];assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
  comparisons=[]
  for phase,traj in [('nominal_transfer',jt),('nominal_descent',desc.solution.joint_trajectory)]:
   previous=np.array(initial[:6]) if phase=='nominal_transfer' else np.array([positions[k] for k in names])
   for i,pt in enumerate(traj.points):
    values=dict(zip(names,previous));values.update(zip(traj.joint_names,pt.positions));goal=np.array([values[k] for k in names]);steps=max(1,math.ceil(np.max(np.abs(goal-previous))/.01))
    for k in range(steps+1):
     st=RobotState();st.is_diff=True;st.joint_state.name=allnames;st.joint_state.position=list(previous+(goal-previous)*k/steps)+g['fingers_actual_m'];v=valid(st)
     if not v['valid']:comparisons.append({'phase':phase,'waypoint':i,'substep':k,'joints':list(st.joint_state.position),**v})
    previous=goal
  result['actual_shape_invalid_nominal_states']=comparisons
  # Complete nominal release/retreat reproduction, then inspect identical states
  # against the recorded physical released-cylinder pose. No collision bypass.
  release=RobotState();release.is_diff=True;release.joint_state.name=allnames;v=dict(zip(allnames,initial));v.update(zip(desc.solution.joint_trajectory.joint_names,desc.solution.joint_trajectory.points[-1].positions));increment=min(.06-v['finger_left_joint'],.06-v['finger_right_joint']);v['finger_left_joint']+=increment;v['finger_right_joint']+=increment;release.joint_state.position=[v[k] for k in allnames]
  fk=GetPositionFK.Request();fk.header.frame_id='base_footprint';fk.fk_link_names=['ur5e_tool0'];fk.robot_state=release;tcp_pose=call(GetPositionFK,'/compute_fk',fk).pose_stamped[0].pose
  def matrix(p):
   t=np.eye(4);t[:3,3]=[p.position.x,p.position.y,p.position.z];t[:3,:3]=Rotation.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix();return t
  tcp=matrix(tcp_pose);remove=AttachedCollisionObject();remove.link_name='ur5e_tool0';remove.object.id='target_payload';remove.object.operation=CollisionObject.REMOVE;q=ApplyPlanningScene.Request();q.scene.is_diff=True;q.scene.robot_state.is_diff=True;q.scene.robot_state.attached_collision_objects=[remove];assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
  def released_body(local):
   co=CollisionObject();co.id='target_payload';co.header.frame_id='base_footprint';co.operation=co.ADD;co.pose=pose(tcp@local);co.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.4,.03])];co.primitive_poses=[identity];q=ApplyPlanningScene.Request();q.scene.is_diff=True;q.scene.robot_state.is_diff=True;q.scene.world.collision_objects=[co];assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
  released_body(local);retreat_states=[('opened',deepcopy(release))];working=deepcopy(release);nominal_ok=True
  def walk(label,goal):
   global working,nominal_ok
   f=GetPositionFK.Request();f.header.frame_id='base_footprint';f.fk_link_names=['ur5e_tool0'];f.robot_state=working;start=matrix(call(GetPositionFK,'/compute_fk',f).pose_stamped[0].pose);count=max(1,math.ceil(np.linalg.norm(goal[:3,3]-start[:3,3])/.005))
   for i in range(1,count+1):
    point=goal.copy();point[:3,3]=start[:3,3]+(goal[:3,3]-start[:3,3])*i/count;request=GetPositionIK.Request();request.ik_request.group_name='robot_arm';request.ik_request.ik_link_name='ur5e_tool0';request.ik_request.avoid_collisions=True;request.ik_request.robot_state=working;request.ik_request.pose_stamped.header.frame_id='base_footprint';request.ik_request.pose_stamped.pose=pose(point);request.ik_request.timeout.nanosec=50000000;answer=call(GetPositionIK,'/compute_ik',request)
    if answer.error_code.val!=1:nominal_ok=False;return
    values=dict(zip(working.joint_state.name,working.joint_state.position));values.update(zip(answer.solution.joint_state.name,answer.solution.joint_state.position));before=dict(zip(working.joint_state.name,working.joint_state.position));step=max(abs(values[k]-before[k]) for k in names)
    if step>.20:nominal_ok=False;return
    working.joint_state.name=allnames;working.joint_state.position=[values[k] for k in allnames];retreat_states.append((label+str(i),deepcopy(working)))
  clear=tcp.copy();clear[:3,3]-=.02*tcp[:3,2];clear[2,3]+=.02;walk('clear',clear);withdraw=clear.copy();f=GetPositionFK.Request();f.header.frame_id='base_footprint';f.fk_link_names=['ur5e_tool0'];f.robot_state=high;above=call(GetPositionFK,'/compute_fk',f).pose_stamped[0].pose;requested_withdraw=float(os.environ.get('OVERNIGHT_WITHDRAW_HEIGHT','.875'));assert .875<=requested_withdraw<=.95;withdraw[2,3]=max(requested_withdraw,above.position.z)
  if nominal_ok:walk('withdraw',withdraw)
  if nominal_ok:
   import xml.etree.ElementTree as ET
   srdf=ET.parse(R/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');stow={x.get('name'):float(x.get('value')) for x in srdf.find("group_state[@name='stowed']")};before=dict(zip(working.joint_state.name,working.joint_state.position))
   for i in range(161):
    state=deepcopy(working);state.joint_state.position=[before[k]+(stow[k]-before[k])*i/160 if k in stow else before[k] for k in allnames];retreat_states.append(('stow'+str(i),state))
  result['nominal_retreat_ik_complete']=nominal_ok;result['nominal_retreat_invalid']=[{'phase':label,**v} for label,st in retreat_states if not (v:=valid(st))['valid']]
  released_body(actual_local);result['actual_retreat_invalid_nominal_states']=[{'phase':label,'joints':list(st.joint_state.position),**v} for label,st in retreat_states if not (v:=valid(st))['valid']];result['retreat_joint_samples']=[{'phase':label,'positions':list(st.joint_state.position)} for label,st in retreat_states];result['joint_names']=allnames;result['actual_released_cylinder_base_matrix']=(tcp@actual_local).tolist();result['retreat_height_candidate_offline_only']=requested_withdraw;result['retreat_states_checked']=len(retreat_states);result['withdraw_target_base_z']=withdraw[2,3]
result['warning']='Collision replay assumes this one measured relative transform stays fixed; it cannot establish observability, dynamic righting or upright post-release stability.';(O/'retained_path_result.json').write_text(json.dumps(result,indent=2,default=list)+'\n');print({k:v for k,v in result.items() if k!='trajectory'});n.destroy_node();rclpy.try_shutdown()
