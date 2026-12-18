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
if os.environ.get('OPENING_ACTUAL_ORACLE')=='1':
 # Offline evaluation ONLY: full recorded relative pose, never a runtime target.
 data=json.loads((ROOT/'docs/verification/grasp_stage3/opening_20261024/geometry.json').read_text());matrix=np.array(data['object_pose_tool_matrix']);payload=scene.robot_state.attached_collision_objects[0].object
 payload.pose.position.x,payload.pose.position.y,payload.pose.position.z=matrix[:3,3]
 quat=Rotation.from_matrix(matrix[:3,:3]).as_quat();payload.pose.orientation.x,payload.pose.orientation.y,payload.pose.orientation.z,payload.pose.orientation.w=quat
 (out/'oracle_provenance.json').write_text(json.dumps({'evaluation_only':True,'runtime_control_uses_truth':False,'matrix':matrix.tolist()}))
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
state=scene.robot_state

from moveit_msgs.msg import AttachedCollisionObject,CollisionObject,Constraints,JointConstraint
from moveit_msgs.srv import GetMotionPlan
state=deepcopy(scene.robot_state);results=[]
def fk_tool(s):
 q=GetPositionFK.Request();q.header.frame_id='base_footprint';q.fk_link_names=['ur5e_tool0'];q.robot_state=s;return call(GetPositionFK,'/compute_fk',q).pose_stamped[0].pose
def transform(p):
 t=np.eye(4);t[:3,3]=[getattr(p.position,k) for k in ['x','y','z']];t[:3,:3]=Rotation.from_quat([getattr(p.orientation,k) for k in ['x','y','z','w']]).as_matrix();return t
def pose(t):
 p=Pose();p.position.x,p.position.y,p.position.z=t[:3,3];q=Rotation.from_matrix(t[:3,:3]).as_quat();p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=q;return p
def segment(name,goal):
 global state
 q=GetCartesianPath.Request();q.header.frame_id='base_footprint';q.start_state=state;q.group_name='robot_arm';q.link_name='ur5e_tool0';q.max_step=.003;q.avoid_collisions=True;q.waypoints=[pose(goal)];q.max_velocity_scaling_factor=.05;q.max_acceleration_scaling_factor=.05
 r=call(GetCartesianPath,'/compute_cartesian_path',q);results.append({'segment':name,'fraction':r.fraction,'code':r.error_code.val,'points':len(r.solution.joint_trajectory.points)})
 (out/(name+'_trajectory.json')).write_text(json.dumps(message_to_ordereddict(r.solution)))
 if r.fraction<.999:raise RuntimeError(name+' incomplete')
 values=dict(zip(state.joint_state.name,state.joint_state.position));values.update(zip(r.solution.joint_trajectory.joint_names,r.solution.joint_trajectory.points[-1].positions));state.joint_state.name=list(values);state.joint_state.position=list(values.values());scene.robot_state=deepcopy(state)
 (out/(name+'_trajectory.json')).write_text(json.dumps(message_to_ordereddict(r.solution)))
try:
 local=np.array(json.loads((ROOT/'docs/verification/grasp_stage3/opening_20261024/geometry.json').read_text())['object_pose_tool_matrix']);current=transform(fk_tool(state));world_axis=current[:3,:3]@local[:3,2]
 correction,_=Rotation.align_vectors(np.array([[0.,0.,1.]]),np.array([world_axis]));upright=current.copy();upright[:3,:3]=correction.as_matrix()@current[:3,:3];centre=current[:3,:3]@local[:3,3]+current[:3,3];upright[:3,3]=centre-upright[:3,:3]@local[:3,3]
 segment('upright_at_high',upright)
 tr=snap['transform'];r=Rotation.from_quat([tr['rotation'][k] for k in ['x','y','z','w']]);b=np.array([tr['translation'][k] for k in ['x','y','z']]);centre=r.inv().apply(np.array([4.5,-4.,.585])-b);release=upright.copy();release[:3,3]=centre-release[:3,:3]@local[:3,3]
 segment('descent',release)
 start_values=dict(zip(state.joint_state.name,state.joint_state.position))
 for step in range(1,13):
  values=dict(start_values)
  for name in ['finger_left_joint','finger_right_joint']:values[name]=start_values[name]+(.06-start_values[name])*step/12
  check=deepcopy(state);check.joint_state.name=list(values);check.joint_state.position=list(values.values());q=GetStateValidity.Request();q.robot_state=check;r=call(GetStateValidity,'/check_state_validity',q)
  if not r.valid:raise RuntimeError('opening collision '+str([(c.contact_body_1,c.contact_body_2,c.depth) for c in r.contacts]))
  state=check
 results.append({'segment':'full_outward_opening','states_checked':12,'passed':True});scene.robot_state=deepcopy(state);q=ApplyPlanningScene.Request();q.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
 q=ApplyPlanningScene.Request();q.scene.is_diff=True;q.scene.robot_state.is_diff=True;q.scene.robot_state.joint_state=state.joint_state;o=AttachedCollisionObject();o.link_name='ur5e_tool0';o.object.id='target_payload';o.object.operation=CollisionObject.REMOVE;q.scene.robot_state.attached_collision_objects=[o];assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
 state.attached_collision_objects=[];scene.robot_state=deepcopy(state);q=GetStateValidity.Request();q.robot_state=state;r=call(GetStateValidity,'/check_state_validity',q)
 if not r.valid:raise RuntimeError('released state collision '+str([(c.contact_body_1,c.contact_body_2,c.depth) for c in r.contacts]))
 results.append({'segment':'detach_keep_world','valid':True})
 clear=release.copy();clear[:3,3]-=.02*release[:3,2];clear[2,3]+=.02;clear[:3,3]-=.01*release[:3,1];segment('outward_up_clearance',clear)
 withdraw=clear.copy();withdraw[2,3]=max(.875,withdraw[2,3]);segment('withdraw',withdraw)
 import xml.etree.ElementTree as ET
 srdf=ET.parse(ROOT/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');q=GetMotionPlan.Request();q.motion_plan_request.group_name='robot_arm';q.motion_plan_request.start_state=state;q.motion_plan_request.pipeline_id='pilz_industrial_motion_planner';q.motion_plan_request.planner_id='PTP';q.motion_plan_request.allowed_planning_time=3.;goal=Constraints()
 for item in srdf.find("group_state[@name='stowed']"):
  c=JointConstraint();c.joint_name=item.get('name');c.position=float(item.get('value'));c.tolerance_above=.001;c.tolerance_below=.001;c.weight=1.;goal.joint_constraints.append(c)
 q.motion_plan_request.goal_constraints=[goal];r=call(GetMotionPlan,'/plan_kinematic_path',q).motion_plan_response;results.append({'segment':'stow','code':r.error_code.val,'points':len(r.trajectory.joint_trajectory.points)})
 if r.error_code.val!=1:raise RuntimeError('stow failed')
 (out/'corrected_tool_release_pose.json').write_text(json.dumps(message_to_ordereddict(pose(release))));answer={'passed':True,'results':results,'evaluation_only':True,'runtime_truth_control':False,'correction_angle_deg':float(np.degrees(correction.magnitude()))}
except Exception as e:answer={'passed':False,'results':results,'error':str(e),'evaluation_only':True,'runtime_truth_control':False}
(out/'upright_candidate.json').write_text(json.dumps(answer,indent=2));print(answer);node.destroy_node();rclpy.try_shutdown()
