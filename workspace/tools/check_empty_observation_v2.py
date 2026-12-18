#!/usr/bin/env python3
"""Plan-only empty-arm winding transit, full world and unknown pickup-zone bound."""
import os,json,copy,yaml,math
from pathlib import Path
import numpy as np,rclpy
from rclpy.action import ActionClient
from moveit_msgs.msg import PlanningScene,CollisionObject,JointConstraint,Constraints,AllowedCollisionEntry
from moveit_msgs.srv import ApplyPlanningScene,GetStateValidity
from moveit_msgs.action import MoveGroup
from geometry_msgs.msg import Pose,TransformStamped
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import StaticTransformBroadcaster
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
from audit_native_quintic import make_trajectory,sample
R=Path(__file__).resolve().parents[1];out=Path(os.environ['PLACE_PROBE_OUTPUT']);src=R/'log/grasp_stage3/runtime/session_20261027_193132_949152'
def fix(v):
 if isinstance(v,dict):return {k:(ord(x) if k=='operation' and isinstance(x,str) else fix(x)) for k,x in v.items()}
 if isinstance(v,list):return [fix(x) for x in v]
 return v
scene=PlanningScene();set_message_fields(scene,fix(json.load(open(src/'evaluation_start_scene.json'))['scene']));scene.is_diff=False;scene.robot_state.attached_collision_objects=[];names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];values=dict(zip(scene.robot_state.joint_state.name,scene.robot_state.joint_state.position));values.update(dict(zip(names,[0,-1.5708,1.5708,0,0,0])));values.update(finger_left_joint=.06,finger_right_joint=.06);scene.robot_state.joint_state.position=[float(values[n]) for n in scene.robot_state.joint_state.name]
co=CollisionObject();co.id='unobserved_pickup_zone_bound';co.header.frame_id='map';co.operation=co.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.6,.5,.18])];p=Pose();p.position.x,p.position.y,p.position.z=4.5,4.,.69;p.orientation.w=1.;co.primitive_poses=[p];scene.world.collision_objects.append(co)
# Match the existing SupportContact(wheel_floor_only=true): physical wheel/ground
# support is expected. No arm, payload, furniture or other pair is allowed.
acm=scene.allowed_collision_matrix
for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
 if name not in acm.entry_names:
  acm.entry_names.append(name)
  for row in acm.entry_values:row.enabled.append(False)
  acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
for wheel in ['left_wheel_link','right_wheel_link']:
 i=acm.entry_names.index(wheel);j=acm.entry_names.index('kitchen_floor');acm.entry_values[i].enabled[j]=True;acm.entry_values[j].enabled[i]=True

rclpy.init();n=rclpy.create_node('empty_observation_plan_only');pub=n.create_publisher(JointState,'/joint_states',10)
def tick():m=copy.deepcopy(scene.robot_state.joint_state);m.header.stamp=n.get_clock().now().to_msg();pub.publish(m)
n.create_timer(.04,tick);tf=TransformStamped();set_message_fields(tf,json.load(open(src/'tf_snapshots.json'))[-3]['transforms']['map<-base_footprint']);tf.header.stamp=n.get_clock().now().to_msg();br=StaticTransformBroadcaster(n);br.sendTransform(tf)
def call(typ,name,q):
 c=n.create_client(typ,name);assert c.wait_for_service(timeout_sec=10);f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.done();return f.result()
for _ in range(20):rclpy.spin_once(n,timeout_sec=.05)
a=ApplyPlanningScene.Request();a.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',a).success
client=ActionClient(n,MoveGroup,'/move_action');assert client.wait_for_server(timeout_sec=10);g=MoveGroup.Goal();g.planning_options.plan_only=True;g.request.group_name='robot_arm';g.request.pipeline_id='pilz_industrial_motion_planner';g.request.planner_id='PTP';g.request.allowed_planning_time=8.;g.request.max_velocity_scaling_factor=.1;g.request.max_acceleration_scaling_factor=.1;g.request.start_state=scene.robot_state;c=Constraints()
for name,pos in zip(names,[-2.331879,-2.865288,1.990366,3.3165143071795864,.611082,1.570796]):c.joint_constraints.append(JointConstraint(joint_name=name,position=pos,tolerance_above=1e-5,tolerance_below=1e-5,weight=1.))
g.request.goal_constraints=[c];f=client.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=10);f=f.result().get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=20);res=f.result().result;result={'plan_error':res.error_code.val,'no_execution':True,'uncertain_target_zone':'known pickup surface footprint, upright objects <=180mm; not runtime object truth','valid':False};trajectory=message_to_ordereddict(res.planned_trajectory.joint_trajectory);(out/'trajectory.json').write_text(json.dumps(trajectory,indent=2))
if res.error_code.val==1:
 ts,coeff=make_trajectory(trajectory);count=0;failure=None
 for t in np.linspace(ts[0],ts[-1],int(math.ceil((ts[-1]-ts[0])/.01))+1):
  q=GetStateValidity.Request();q.robot_state=copy.deepcopy(scene.robot_state);v=dict(zip(q.robot_state.joint_state.name,q.robot_state.joint_state.position));v.update(dict(zip(trajectory['joint_names'],sample(ts,coeff,float(t)))));q.robot_state.joint_state.position=[float(v[n]) for n in q.robot_state.joint_state.name];r=call(GetStateValidity,'/check_state_validity',q);count+=1
  if not r.valid:failure={'time':float(t),'contacts':message_to_ordereddict(r)['contacts']};break
 result.update(valid=failure is None,samples=count,quintic_sample_dt_s=.01,failure=failure)
(out/'empty_transit_result.json').write_text(json.dumps(result,indent=2)+'\n');print(result);n.destroy_node();rclpy.shutdown()
