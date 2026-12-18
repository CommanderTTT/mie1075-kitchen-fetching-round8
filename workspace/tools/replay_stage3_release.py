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
release_wall=next(x['wall'] for x in json.loads((folder/'feedback.json').read_text()) if x['msg'].get('current_step')=='CLEAR_RELEASE')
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

from moveit_msgs.msg import AttachedCollisionObject, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
state=deepcopy(scene.robot_state)
r=ApplyPlanningScene.Request();r.scene.is_diff=True;r.scene.robot_state.is_diff=True
detach=AttachedCollisionObject();detach.link_name='ur5e_tool0';detach.object.id='target_payload';detach.object.operation=bytes([1]);r.scene.robot_state.attached_collision_objects=[detach]
assert call(ApplyPlanningScene,'/apply_planning_scene',r).success
q=GetPlanningScene.Request();q.components.components=1023
post=call(GetPlanningScene,'/get_planning_scene',q).scene
(out/'post_detach_scene.json').write_text(json.dumps(message_to_ordereddict(post),indent=2)+'\n')
state=post.robot_state
checks=[]
for label,jaws in [('actual_open',list(gripper['feedback']['positions'])),('closed_stale',[values['finger_left_joint'],0.0]),('symmetric_open',[.06,.06])]:
 s=deepcopy(state);v=dict(zip(s.joint_state.name,s.joint_state.position));v.update(zip(['finger_left_joint','finger_right_joint'],jaws));s.joint_state.name=list(v);s.joint_state.position=list(v.values());s.is_diff=True
 req=GetStateValidity.Request();req.robot_state=s;req.group_name='';result=call(GetStateValidity,'/check_state_validity',req)
 checks.append({'label':label,'jaws':jaws,'valid':result.valid,'contacts':[{'pair':[c.contact_body_1,c.contact_body_2],'depth':c.depth,'position':message_to_ordereddict(c.position)} for c in result.contacts]})
 if label=='actual_open':actual=s
q=GetPositionFK.Request();q.header.frame_id='base_footprint';q.fk_link_names=['ur5e_tool0'];q.robot_state=actual;pose=call(GetPositionFK,'/compute_fk',q).pose_stamped[0].pose
rotation=Rotation.from_quat([getattr(pose.orientation,k) for k in ['x','y','z','w']]);xyz=np.array([getattr(pose.position,k) for k in ['x','y','z']]);clear=xyz-.02*rotation.as_matrix()[:,2]+[0,0,.02];results=[]
for label,goal in [('clear',clear),('withdraw',[clear[0],clear[1],.875])]:
 target=deepcopy(pose);target.position.x,target.position.y,target.position.z=goal
 c=GetCartesianPath.Request();c.header.frame_id='base_footprint';c.start_state=actual;c.group_name='robot_arm';c.link_name='ur5e_tool0';c.max_step=.002;c.avoid_collisions=True;c.waypoints=[target];c.max_velocity_scaling_factor=.05;c.max_acceleration_scaling_factor=.05
 result=call(GetCartesianPath,'/compute_cartesian_path',c);results.append({'segment':label,'fraction':result.fraction,'code':result.error_code.val})
 if result.fraction<.999:break
 vals=dict(zip(actual.joint_state.name,actual.joint_state.position));vals.update(zip(result.solution.joint_trajectory.joint_names,result.solution.joint_trajectory.points[-1].positions));actual.joint_state.name=list(vals);actual.joint_state.position=list(vals.values());actual.is_diff=True

if results and all(x['fraction']>.999 for x in results):
 from moveit_msgs.srv import GetMotionPlan
 from moveit_msgs.msg import Constraints,JointConstraint
 import xml.etree.ElementTree as ET
 q=GetMotionPlan.Request();r=q.motion_plan_request;r.start_state=actual;r.group_name='robot_arm';r.pipeline_id='pilz_industrial_motion_planner';r.planner_id='PTP';r.allowed_planning_time=3.;r.max_velocity_scaling_factor=.1;r.max_acceleration_scaling_factor=.1;c=Constraints()
 for j in ET.parse(ROOT/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf').find("group_state[@name='stowed']"):
  c.joint_constraints.append(JointConstraint(joint_name=j.get('name'),position=float(j.get('value')),tolerance_above=.0001,tolerance_below=.0001,weight=1.))
 r.goal_constraints=[c];response=call(GetMotionPlan,'/plan_kinematic_path',q).motion_plan_response;results.append({'segment':'stow','code':response.error_code.val,'points':len(response.trajectory.joint_trajectory.points)})
(out/'release_replay.json').write_text(json.dumps({'no_execution':True,'joints':values,'checks':checks,'paths':results,'attached_after':len(post.robot_state.attached_collision_objects),'world_payload_count':sum(x.id=='target_payload' for x in post.world.collision_objects)},indent=2)+'\n');print(checks,results);node.destroy_node();rclpy.try_shutdown()
