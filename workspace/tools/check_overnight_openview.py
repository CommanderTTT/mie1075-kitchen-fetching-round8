#!/usr/bin/env python3
"""Offline hand-opening collision plan from saved failed observation; no execution."""
import json,os,math,time
from pathlib import Path
from copy import deepcopy
import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose,TransformStamped
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.msg import CollisionObject,AllowedCollisionEntry,Constraints,JointConstraint,RobotState
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene,GetStateValidity,GetMotionPlan
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path(__file__).resolve().parents[1];O=Path(os.environ['PLACE_PROBE_OUTPUT']);T=next(x for x in json.load(open(R/'docs/verification/stage4/overnight_reliability_speed/trials.json')) if x['id']=='M02_v2_h12_B');S=Path(T['session']);arm=json.load(open(S/'controller_states.json'))[-1]['msg'];names=list(arm['joint_names'])+['finger_left_joint','finger_right_joint'];initial=list(arm['feedback']['positions'])+[0.,0.];dock=json.load(open(next(S.glob('precision_pickup_*json'))))['last_estimate'];rclpy.init();n=rclpy.create_node('overnight_openview_offline');pub=n.create_publisher(JointState,'/joint_states',10)
def publish():
 x=JointState();x.header.stamp=n.get_clock().now().to_msg();x.name=names;x.position=initial;x.velocity=[0.]*8;pub.publish(x)
n.create_timer(.04,publish);tf=StaticTransformBroadcaster(n);t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_footprint';t.transform.translation.x=dock[0];t.transform.translation.y=dock[1];t.transform.rotation.z=math.sin(dock[2]/2);t.transform.rotation.w=math.cos(dock[2]/2);tf.sendTransform(t)
def call(typ,path,req,timeout=15):
 c=n.create_client(typ,path);assert c.wait_for_service(timeout_sec=timeout);f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout);assert f.done(),path;return f.result()
for _ in range(15):rclpy.spin_once(n,timeout_sec=.05)
g=GetPlanningScene.Request();g.components.components=1023;matrix=call(GetPlanningScene,'/get_planning_scene',g).scene.allowed_collision_matrix
for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
 if name not in matrix.entry_names:
  matrix.entry_names.append(name)
  for e in matrix.entry_values:e.enabled.append(False)
  matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
floor=matrix.entry_names.index('kitchen_floor')
for name in ['left_wheel_link','right_wheel_link']:
 i=matrix.entry_names.index(name);matrix.entry_values[i].enabled[floor]=True;matrix.entry_values[floor].enabled[i]=True
req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True;req.scene.allowed_collision_matrix=matrix
for box in json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes']:
 c=CollisionObject();c.id=box['id'];c.header.frame_id='map';c.operation=c.ADD;c.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,box['size'])))];p=Pose();p.position.x,p.position.y,p.position.z=map(float,box['center']);p.orientation.w=1.;c.primitive_poses=[p];req.scene.world.collision_objects.append(c)
# Scenario preparation/evaluation-only known object pose. Runtime detection remains RGB-D.
c=CollisionObject();c.id='offline_pickup_object';c.header.frame_id='map';c.operation=c.ADD;c.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.4,.03])];p=Pose();p.position.x=4.46;p.position.y=3.98;p.position.z=.8;p.orientation.w=1.;c.primitive_poses=[p];req.scene.world.collision_objects.append(c);assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
state=RobotState();state.is_diff=True;state.joint_state.name=names;state.joint_state.position=initial
rows=[]
def check(values,label):
 st=deepcopy(state);st.joint_state.position=values;v=GetStateValidity.Request();v.robot_state=st;a=call(GetStateValidity,'/check_state_validity',v);rows.append({'label':label,'valid':a.valid,'contacts':[{'pair':[c.contact_body_1,c.contact_body_2],'depth':c.depth} for c in a.contacts]})
for opening in np.linspace(0,.04,21):check(initial[:6]+[float(opening)]*2,f'opening{opening:.3f}')
q=GetMotionPlan.Request();m=q.motion_plan_request;m.group_name='hand';m.start_state=state;m.pipeline_id='ompl';m.allowed_planning_time=3.;m.max_velocity_scaling_factor=.1;m.max_acceleration_scaling_factor=.1;k=Constraints()
for name in names[-2:]:k.joint_constraints.append(JointConstraint(joint_name=name,position=.04,tolerance_above=.0001,tolerance_below=.0001,weight=1.))
m.goal_constraints=[k];p=call(GetMotionPlan,'/plan_kinematic_path',q).motion_plan_response
for i,point in enumerate(p.trajectory.joint_trajectory.points):
 values=dict(zip(names,initial));values.update(zip(p.trajectory.joint_trajectory.joint_names,point.positions));check([values[k] for k in names],f'planned{i}')
result={'source_session':str(S),'base_map_from_recorded_laser_estimate':dock,'initial_joints':dict(zip(names,initial)),'unchanged_open_target_m':.04,'opening_sweep':rows,'plan_code':p.error_code.val,'trajectory':message_to_ordereddict(p.trajectory),'no_execution':True,'all_valid':bool(p.error_code.val==1 and all(x['valid'] for x in rows))};(O/'openview_result.json').write_text(json.dumps(result,indent=2)+'\n');print('all_valid',result['all_valid']);n.destroy_node();rclpy.try_shutdown()
