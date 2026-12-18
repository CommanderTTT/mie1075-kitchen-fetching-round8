#!/usr/bin/env python3
"""Replay saved observations/state into plan-only BT. No execution nodes/clients."""
import os,json,time,subprocess,signal,math
from pathlib import Path
from copy import deepcopy
import numpy as np,yaml,rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped,Pose
from tf2_ros import StaticTransformBroadcaster
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
from moveit_msgs.msg import PlanningScene,CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from pick_place_orchestrator.action import PickPlaceMission
from moveit_configs_utils import MoveItConfigsBuilder
from perception_stage2.core import process
R=Path(__file__).resolve().parents[1];out=Path(os.environ['PLACE_PROBE_OUTPUT']);s=R/'log/grasp_stage3/runtime/session_20261027_193132_949152';cls=os.environ.get('KITCHEN_PROBE_CLASS','salt_jar');registry=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'];spec=registry[cls]
def fix(v):
 if isinstance(v,dict):return {k:(ord(x) if k=='operation' and isinstance(x,str) else fix(x)) for k,x in v.items()}
 if isinstance(v,list):return [fix(x) for x in v]
 return v
rclpy.init();n=rclpy.create_node('short_object_plan_only');scene=PlanningScene();set_message_fields(scene,fix(json.load(open(s/'evaluation_start_scene.json'))['scene']));scene.is_diff=False;pub=n.create_publisher(JointState,'/joint_states',10)
initial=deepcopy(scene.robot_state.joint_state)
for i,name in enumerate(initial.name):
 if name in ['finger_left_joint','finger_right_joint']:initial.position[i]=.06
scene.robot_state.joint_state=initial
n.create_timer(.04,lambda:publish())
def publish():m=deepcopy(initial);m.header.stamp=n.get_clock().now().to_msg();pub.publish(m)
snap=json.load(open(s/'tf_snapshots.json'))[-3]['transforms']['map<-base_footprint'];tf=TransformStamped();set_message_fields(tf,snap);tf.header.stamp=n.get_clock().now().to_msg();br=StaticTransformBroadcaster(n);br.sendTransform(tf)
def call(kind,name,req):
 c=n.create_client(kind,name);assert c.wait_for_service(timeout_sec=12);f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=12);assert f.done();return f.result()
# Independent class recognition on recorded RGB-D. No Gazebo pose lookup.
found={};capture=None
for file in sorted((s/'frames').glob('*.npz')):
 d=np.load(file);pred={c:process(d['rgb'],d['depth'],d['k'],d['transform'],c) for c in registry}
 if all(v['success'] and v['confidence']>=.65  for v in pred.values()):found=pred;capture=str(file);break
assert found,'no paired reliable saved observation';goalpose=None
from scipy.spatial.transform import Rotation
tr=snap['transform'];rot=Rotation.from_quat([tr['rotation'][k] for k in ['x','y','z','w']]);translation=np.array([tr['translation'].get(k,0.) for k in 'xyz'])
for c,pred in found.items():
 pos=rot.apply(pred['position'])+translation;p=Pose();p.position.x,p.position.y,p.position.z=map(float,pos);p.orientation.w=1.
 if c==cls:goalpose=p
 else:
  co=CollisionObject();co.header.frame_id='map';co.id='observed_'+c;co.operation=co.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[registry[c]['height'],registry[c]['radius']])];co.primitive_poses=[p];scene.world.collision_objects.append(co)
for _ in range(20):rclpy.spin_once(n,timeout_sec=.05)
req=ApplyPlanningScene.Request();req.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',req).success

from moveit_msgs.srv import GetPlanningScene,GetCartesianPath,GetStateValidity
from moveit_msgs.msg import PlanningSceneComponents,AllowedCollisionEntry
q=GetPlanningScene.Request();q.components.components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX;matrix=call(GetPlanningScene,'/get_planning_scene',q).scene.allowed_collision_matrix
for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
 if name not in matrix.entry_names:
  matrix.entry_names.append(name)
  for row in matrix.entry_values:row.enabled.append(False)
  matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
i=matrix.entry_names.index('kitchen_floor')
for name in ['left_wheel_link','right_wheel_link']:
 j=matrix.entry_names.index(name);matrix.entry_values[i].enabled[j]=True;matrix.entry_values[j].enabled[i]=True
q=ApplyPlanningScene.Request();q.scene.is_diff=True;q.scene.robot_state.is_diff=True;q.scene.allowed_collision_matrix=matrix;assert call(ApplyPlanningScene,'/apply_planning_scene',q).success
recorded=json.load(open(s/'preflight_trajectories.json'))[1]['joint_trajectory'];start=deepcopy(scene.robot_state);values=dict(zip(start.joint_state.name,start.joint_state.position));values.update(zip(recorded['joint_names'],recorded['points'][-1]['positions']));start.joint_state.name=list(values);start.joint_state.position=list(values.values());start.is_diff=True
accepted=json.load(open(s/'accepted_targets.json'))[0];goal=Pose();set_message_fields(goal,accepted['pose']);yaw=math.atan2(goal.position.y-tr['translation']['y'],goal.position.x-tr['translation']['x']);goal.position.x-=.055*math.cos(yaw);goal.position.y-=.055*math.sin(yaw);goal.orientation.x=-math.sqrt(.5)*math.sin(yaw/2);goal.orientation.y=math.sqrt(.5)*math.cos(yaw/2);goal.orientation.z=math.sqrt(.5)*math.sin(yaw/2);goal.orientation.w=math.sqrt(.5)*math.cos(yaw/2)
req=GetCartesianPath.Request();req.header.frame_id='map';req.start_state=start;req.group_name='robot_arm';req.link_name='ur5e_tool0';req.max_step=.005;req.avoid_collisions=False;req.waypoints=[goal];req.max_velocity_scaling_factor=.10;req.max_acceleration_scaling_factor=.10
raw=call(GetCartesianPath,'/compute_cartesian_path',req);invalid=[]
for index,point in enumerate(raw.solution.joint_trajectory.points):
 state=deepcopy(start);values=dict(zip(state.joint_state.name,state.joint_state.position));values.update(zip(raw.solution.joint_trajectory.joint_names,point.positions));state.joint_state.name=list(values);state.joint_state.position=list(values.values());q=GetStateValidity.Request();q.robot_state=state;q.group_name='';r=call(GetStateValidity,'/check_state_validity',q)
 if not r.valid:invalid.append({'index':index,'joint_names':raw.solution.joint_trajectory.joint_names,'positions':point.positions.tolist() if hasattr(point.positions,'tolist') else list(point.positions),'contacts':message_to_ordereddict(r)['contacts']})
(out/'failure_replay.json').write_text(json.dumps({'original_log_first_invalid_index':4,'original_log_points':23,'original_raw_failed_trajectory_unavailable':True,'reconstructed_cartesian_step_m':.005,'reconstructed_fraction':raw.fraction,'first_invalid':invalid[0] if invalid else None,'invalid_states':invalid,'trajectory':message_to_ordereddict(raw.solution),'no_execution':True,'scope':'unchecked path is diagnostic ONLY, every returned point independently collision-checked; indices are not asserted identical to original Pilz time discretization'},indent=2)+'\n');n.destroy_node();rclpy.try_shutdown()
