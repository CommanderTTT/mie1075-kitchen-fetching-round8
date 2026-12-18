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
record=json.loads((folder/('planning_scene_'+os.environ.get('ALIGN_REPLAY_STEP','VERIFY_HIGH_PAYLOAD')+'.json')).read_text())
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
if os.environ.get('ALIGN_CENTRED')=='1':
 vals=dict(zip(scene.robot_state.joint_state.name,scene.robot_state.joint_state.position));vals['finger_left_joint']=.025;vals['finger_right_joint']=.025;scene.robot_state.joint_state.name=list(vals);scene.robot_state.joint_state.position=list(vals.values());scene.robot_state.attached_collision_objects[0].object.pose.position.y=0.;scene.robot_state.attached_collision_objects[0].object.pose.position.z=float(os.environ.get('ALIGN_DEPTH','.035'))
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
if os.environ.get('PLACE_PROBE_CPP')=='1':
 assert os.environ.get('PLACE_CPP_TREE') in ['stage3_opening_plan.xml','stage3_alignment_plan.xml'],'Offline opening probe only permits the plan-only tree'
 import subprocess,signal
 from rclpy.action import ActionClient
 from pick_place_orchestrator.action import PickPlaceMission
 process=subprocess.Popen(['ros2','launch','pick_place_orchestrator','stage3_orchestrator.launch.py','tree:='+os.environ.get('PLACE_CPP_TREE','stage3_place_plan.xml')],stdout=(out/'cpp_startup.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
 try:
  client=ActionClient(node,PickPlaceMission,'/pick_place_mission')
  if not client.wait_for_server(timeout_sec=15):raise RuntimeError('plan-only server unavailable')
  goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='map';goal.pick_pose.pose.orientation.w=1.;goal.place_pose.header.frame_id='map';goal.place_pose.pose.position.x=4.5;goal.place_pose.pose.position.y=-4.;goal.place_pose.pose.position.z=.58+float(os.environ.get('OPENING_HEIGHT_DELTA','0.0'));goal.place_pose.pose.orientation.w=1.
  future=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,future,timeout_sec=5);handle=future.result();result=handle.get_result_async();rclpy.spin_until_future_complete(node,result,timeout_sec=45)
  if not result.done():raise RuntimeError('plan-only result timeout')
  (out/'cpp_result.json').write_text(json.dumps(message_to_ordereddict(result.result()),indent=2))
 finally:
  os.killpg(process.pid,signal.SIGINT)
  try:process.wait(timeout=4)
  except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=2)
 if os.environ.get('OPENING_DIAGNOSTIC')!='1':node.destroy_node();rclpy.try_shutdown();raise SystemExit(0)

q=GetPositionFK.Request();q.header.frame_id='base_footprint';q.fk_link_names=['ur5e_tool0'];q.robot_state=state
fk=call(GetPositionFK,'/compute_fk',q);pose=deepcopy(fk.pose_stamped[0].pose)
tr=snap['transform'];rot=Rotation.from_quat([tr['rotation'][k] for k in ['x','y','z','w']]);base=np.array([tr['translation'][k] for k in ['x','y','z']]);goal=rot.inv().apply(np.array([4.5,-4.,.685+float(os.environ.get('OPENING_HEIGHT_DELTA','0.0'))])-base);pose.position.x,pose.position.y,pose.position.z=goal
results=[]
for avoid in [True,False]:
 c=GetCartesianPath.Request();c.header.frame_id='base_footprint';c.start_state=state;c.group_name='robot_arm';c.link_name='ur5e_tool0';c.max_step=.005;c.avoid_collisions=avoid;c.waypoints=[pose];c.max_velocity_scaling_factor=.1;c.max_acceleration_scaling_factor=.1
 path=call(GetCartesianPath,'/compute_cartesian_path',c);row={'avoid_collisions':avoid,'fraction':path.fraction,'error_code':path.error_code.val,'invalid_states':[]}
 # Unchecked path is ONLY a diagnostic: no trajectory execution client exists.
 for index,point in enumerate(path.solution.joint_trajectory.points):
  s=deepcopy(state);values=dict(zip(s.joint_state.name,s.joint_state.position));values.update(zip(path.solution.joint_trajectory.joint_names,point.positions));s.joint_state.name=list(values);s.joint_state.position=list(values.values());s.is_diff=True
  v=GetStateValidity.Request();v.robot_state=s;v.group_name='';valid=call(GetStateValidity,'/check_state_validity',v)
  if not valid.valid:row['invalid_states'].append({'index':index,'contacts':[{'pair':[x.contact_body_1,x.contact_body_2],'depth':x.depth} for x in valid.contacts]})
 results.append(row)
(out/'recorded_scene_result.json').write_text(json.dumps({'session':str(folder),'no_execution':True,'ground_truth_used':False,'release_target_base':goal.tolist(),'paths':results},indent=2)+'\n')
print(json.dumps(results,indent=2));node.destroy_node();rclpy.try_shutdown()
