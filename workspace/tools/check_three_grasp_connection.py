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
R=Path(__file__).resolve().parents[1];out=Path(os.environ['PLACE_PROBE_OUTPUT']);s=Path(os.environ['THREE_REPLAY_SESSION']);cls=os.environ.get('KITCHEN_PROBE_CLASS','salt_jar');registry=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'];spec=registry[cls]
def fix(v):
 if isinstance(v,dict):return {k:(ord(x) if k=='operation' and isinstance(x,str) else fix(x)) for k,x in v.items()}
 if isinstance(v,list):return [fix(x) for x in v]
 return v
rclpy.init();n=rclpy.create_node('three_object_plan_only');scene=PlanningScene();set_message_fields(scene,fix(json.load(open(s/'evaluation_start_scene.json'))['scene']));scene.is_diff=False;pub=n.create_publisher(JointState,'/joint_states',10)
initial=deepcopy(scene.robot_state.joint_state)
for i,name in enumerate(initial.name):
 if name in ['finger_left_joint','finger_right_joint']:initial.position[i]=.06
if os.environ.get('SHORT_WRIST1_TURN')=='1':initial.position[list(initial.name).index('ur5e_wrist_1_joint')]+=2*math.pi
scene.robot_state.joint_state=initial
n.create_timer(.04,lambda:publish())
def publish():m=deepcopy(initial);m.header.stamp=n.get_clock().now().to_msg();pub.publish(m)
snap=next(x['transforms']['map<-base_footprint'] for x in reversed(json.load(open(s/'tf_snapshots.json'))) if 'map<-base_footprint' in x['transforms']);tf=TransformStamped();set_message_fields(tf,snap);tf.header.stamp=n.get_clock().now().to_msg();br=StaticTransformBroadcaster(n);br.sendTransform(tf)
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
 pos=rot.apply(pred['position'])+translation;p=Pose();p.position.x,p.position.y,p.position.z=map(float,pos);q=rot*Rotation.from_quat(pred.get('orientation',[0,0,0,1]));p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,q.as_quat())
 if c==cls:goalpose=p
 else:
  co=CollisionObject();co.header.frame_id='map';co.id='observed_'+c;co.operation=co.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[registry[c]['width'],registry[c]['depth'],registry[c]['height']]) if registry[c].get('shape')=='box' else SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[registry[c]['height'],registry[c]['radius']])];co.primitive_poses=[p];scene.world.collision_objects.append(co)
for _ in range(20):rclpy.spin_once(n,timeout_sec=.05)
req=ApplyPlanningScene.Request();req.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
bt=out/'plan_only.xml';bt.write_text('<root BTCPP_format="4"><BehaviorTree ID="Short"><Sequence><SupportContact enable="true" wheel_floor_only="true"/><TargetAcquisition pose="{pick_pose}"/><PlanKitchenGrasp target_pose="{pick_pose}" require_transport="' + ('false' if os.environ.get('SHORT_PICK_ONLY')=='1' else 'true') + '" pregrasp_joints="{pre}" grasp_joints="{grasp}" lift_joints="{lift}" transport_joints="{transport}"/></Sequence></BehaviorTree></root>')
config=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(mappings={'ros2_control_hardware_type':'mock'}).to_moveit_configs().to_dict();config.update(kitchen_grasp_style=os.environ.get('SHORT_GRASP_STYLE','side'),use_sim_time=False,bt_xml_path=str(bt),stage3_capture_trajectories=True,kitchen_objects_enabled=True,kitchen_target_class=cls,kitchen_payload_shape=spec.get('shape','cylinder'),kitchen_payload_width=spec.get('width',.05),kitchen_payload_depth=spec.get('depth',.04),kitchen_payload_height=spec['height'],kitchen_payload_radius=spec['radius'],kitchen_supported_center=.38+spec['height']/2,kitchen_grasp_height=spec['top_tcp_offset_m'] if os.environ.get('SHORT_GRASP_STYLE')=='top' else 0.,kitchen_closing_position=spec['closing_position']);
if os.environ.get('SHORT_CARRY_CANDIDATE'):
 candidate=json.load(open(R/os.environ['SHORT_CARRY_CANDIDATE']));config.update(kitchen_transport_joints=candidate['endpoint'],kitchen_transport_planner='LIN')
if os.environ.get('SHORT_GRASP_HEIGHT'):config['kitchen_grasp_height']=float(os.environ['SHORT_GRASP_HEIGHT'])
param=out/'node.yaml';param.write_text(yaml.safe_dump({'/**':{'ros__parameters':config}}));env=os.environ.copy();env['GRASP_EVIDENCE']=str(out)
proc=subprocess.Popen(['ros2','run','pick_place_orchestrator','orchestrator_node','--ros-args','--params-file',str(param)],env=env,stdout=(out/'cpp.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
try:
 client=ActionClient(n,PickPlaceMission,'/pick_place_mission');assert client.wait_for_server(timeout_sec=15);goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='map';goal.pick_pose.header.stamp=n.get_clock().now().to_msg();goal.pick_pose.pose=goalpose;goal.place_pose=goal.pick_pose
 future=client.send_goal_async(goal);rclpy.spin_until_future_complete(n,future,timeout_sec=5);handle=future.result();future=handle.get_result_async();rclpy.spin_until_future_complete(n,future,timeout_sec=130);assert future.done(),'plan-only timeout';(out/'connection_result.json').write_text(json.dumps({'class':cls,'capture':capture,'observation_results':found,'result':message_to_ordereddict(future.result()),'no_execution':True},indent=2)+'\n')
finally:
 os.killpg(proc.pid,signal.SIGINT)
 try:proc.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=2)
 n.destroy_node();rclpy.try_shutdown()
