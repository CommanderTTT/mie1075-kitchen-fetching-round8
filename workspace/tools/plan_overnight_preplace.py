#!/usr/bin/env python3
"""MoveIt-only candidate height preplacement corridor; no execution clients."""
import os,json,time,math,xml.etree.ElementTree as E
from copy import deepcopy
from pathlib import Path
import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose,TransformStamped
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene,GetPositionFK,GetPositionIK,GetMotionPlan,GetStateValidity
from moveit_msgs.msg import CollisionObject,AttachedCollisionObject,AllowedCollisionEntry,Constraints,JointConstraint
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path(__file__).resolve().parents[1];O=Path(os.environ['PLACE_PROBE_OUTPUT']);rclpy.init();n=rclpy.create_node('overnight_preplace_offline');names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];s=E.parse(R/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');q=lambda name:[float(j.get('value')) for j in s.find(f"group_state[@name='{name}']")];transport=q('stage3_transport');legacy=q('place_ready');pub=n.create_publisher(JointState,'/joint_states',10)
def publish():
 from std_msgs.msg import Header
 pub.publish(JointState(header=Header(stamp=n.get_clock().now().to_msg()),name=names+['finger_left_joint','finger_right_joint'],position=transport+[.025,.025],velocity=[0.]*8))
n.create_timer(.04,publish);broadcaster=StaticTransformBroadcaster(n);t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_footprint';t.transform.translation.x=4.5;t.transform.translation.y=-3.18;t.transform.rotation.z=-math.sqrt(.5);t.transform.rotation.w=math.sqrt(.5);broadcaster.sendTransform(t)
def call(typ,path,req,timeout=15):
 c=n.create_client(typ,path);assert c.wait_for_service(timeout_sec=timeout);f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout);assert f.done(),path;return f.result()
for _ in range(10):rclpy.spin_once(n,timeout_sec=.05)
base=GetPlanningScene.Request();base.components.components=1023;model=call(GetPlanningScene,'/get_planning_scene',base).scene
matrix=model.allowed_collision_matrix
for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
 if name not in matrix.entry_names:
  matrix.entry_names.append(name)
  for e in matrix.entry_values:e.enabled.append(False)
  matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
floor=matrix.entry_names.index('kitchen_floor')
for name in ['left_wheel_link','right_wheel_link']:
 i=matrix.entry_names.index(name);matrix.entry_values[floor].enabled[i]=True;matrix.entry_values[i].enabled[floor]=True
req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True;req.scene.allowed_collision_matrix=matrix
for box in json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes']:
 co=CollisionObject();co.id=box['id'];co.header.frame_id='map';co.operation=CollisionObject.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,box['size'])))];p=Pose();p.position.x,p.position.y,p.position.z=map(float,box['center']);p.orientation.w=1.;co.primitive_poses=[p];req.scene.world.collision_objects.append(co)
req.scene.robot_state.joint_state.name=names+['finger_left_joint','finger_right_joint'];req.scene.robot_state.joint_state.position=transport+[.025,.025];assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
state=deepcopy(req.scene.robot_state);fk=GetPositionFK.Request();fk.header.frame_id='base_footprint';fk.fk_link_names=['ur5e_tool0'];fk.robot_state=deepcopy(state);fk.robot_state.joint_state.position=legacy+[.025,.025];nominal=call(GetPositionFK,'/compute_fk',fk).pose_stamped[0];rows=[]
for h in [.10,.12,.14]:
 attached=AttachedCollisionObject();attached.link_name='ur5e_tool0';attached.touch_links=['finger_left','finger_right','ur5e_tool0','ur5e_flange'];co=attached.object;co.header.frame_id='ur5e_tool0';co.id='target_payload';co.operation=CollisionObject.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.4,.03])];p=Pose();p.position.x=h;p.position.z=.055;p.orientation.y=p.orientation.w=math.sqrt(.5);co.primitive_poses=[p];apply=ApplyPlanningScene.Request();apply.scene.is_diff=True;apply.scene.robot_state.is_diff=True;apply.scene.robot_state.attached_collision_objects=[attached];assert call(ApplyPlanningScene,'/apply_planning_scene',apply).success
 start=deepcopy(state);start.attached_collision_objects=[attached];target=deepcopy(nominal);target.pose.position.z+=h-.10;ik=GetPositionIK.Request();ik.ik_request.group_name='robot_arm';ik.ik_request.ik_link_name='ur5e_tool0';ik.ik_request.avoid_collisions=True;ik.ik_request.robot_state=deepcopy(start);ik.ik_request.robot_state.joint_state.position=legacy+[.025,.025];ik.ik_request.pose_stamped=target;ik.ik_request.timeout.sec=1;answer=call(GetPositionIK,'/compute_ik',ik);row={'height':h,'ik_code':answer.error_code.val,'nominal_tcp':message_to_ordereddict(nominal),'target_tcp':message_to_ordereddict(target),'strict_touch_links':attached.touch_links}
 if answer.error_code.val==1:
  values=dict(zip(answer.solution.joint_state.name,answer.solution.joint_state.position));goal=[values[x] for x in names];row['preplace_joints']=goal;plan=GetMotionPlan.Request();m=plan.motion_plan_request;m.group_name='robot_arm';m.start_state=start;m.pipeline_id='pilz_industrial_motion_planner';m.planner_id='LIN';m.max_velocity_scaling_factor=.15;m.max_acceleration_scaling_factor=.10;m.allowed_planning_time=5.;constraint=Constraints()
  for name,value in zip(names,goal):constraint.joint_constraints.append(JointConstraint(joint_name=name,position=value,tolerance_above=.0001,tolerance_below=.0001,weight=1.))
  m.goal_constraints=[constraint];result=call(GetMotionPlan,'/plan_kinematic_path',plan).motion_plan_response;row['lin_code']=result.error_code.val;row['trajectory']=message_to_ordereddict(result.trajectory);row['invalid_states']=[]
  for i,point in enumerate(result.trajectory.joint_trajectory.points):
   st=deepcopy(start);v=dict(zip(st.joint_state.name,st.joint_state.position));v.update(zip(result.trajectory.joint_trajectory.joint_names,point.positions));st.joint_state.name=list(v);st.joint_state.position=list(v.values());valid=GetStateValidity.Request();valid.robot_state=st;vr=call(GetStateValidity,'/check_state_validity',valid)
   if not vr.valid:row['invalid_states'].append({'index':i,'contacts':[{'pair':[c.contact_body_1,c.contact_body_2],'depth':c.depth} for c in vr.contacts]})
 rows.append(row);(O/'preplace_candidates.json').write_text(json.dumps(rows,indent=2)+'\n')
print([(r['height'],r.get('ik_code'),r.get('lin_code'),len(r.get('invalid_states',[]))) for r in rows]);n.destroy_node();rclpy.try_shutdown()
