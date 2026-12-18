#!/usr/bin/env python3
"""Offline connected PlanPlace screening using exact recorded RC4 held state.
No Gazebo, no execution. Fresh isolated planning scene per probe process.
"""
import os,sys,json,math,time,subprocess,signal,copy
from pathlib import Path
import yaml
import rclpy
from scipy.spatial.transform import Rotation
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose,TransformStamped
from sensor_msgs.msg import JointState
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
from moveit_configs_utils import MoveItConfigsBuilder
from pick_place_orchestrator.action import PickPlaceMission
R=Path(__file__).resolve().parents[2];out=Path(os.environ['PLACE_PROBE_OUTPUT']);cls=os.environ.get('KITCHEN_PROBE_CLASS','salt_jar');targets=yaml.safe_load((R/'config/continuous_delivery_targets.yaml').read_text());target=next(v for v in targets['targets'].values() if v['object_class']==cls);dock=target['docking_candidates_xyz_yaw'][int(os.environ.get('COUNTER_DOCK_INDEX','0'))];spec=json.loads((R/'src/perception_stage2/perception_stage2/kitchen_objects.json').read_text())['objects'][cls]
source=R/'log/grasp_stage3/runtime'/('session_20261028_133055_182984' if cls=='salt_jar' else 'session_20261028_132437_246179');saved=sorted(source.glob('kitchen_placement_*_scene.yaml'))[0];scene=yaml.safe_load(saved.read_text());state=scene['robot_state'];attachment=next(a for a in state['attached_collision_objects'] if a['object']['id']=='target_payload');attachment['object']['id']='payload_'+cls
rclpy.init();n=rclpy.create_node('continuous_counter_plan');pub=n.create_publisher(JointState,'/joint_states',10)
def publish():
 m=JointState();set_message_fields(m,state['joint_state']);m.header.stamp=n.get_clock().now().to_msg();pub.publish(m)
n.create_timer(.025,publish);tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_footprint';tf.transform.translation.x=dock[0];tf.transform.translation.y=dock[1];tf.transform.rotation.z=math.sin(dock[2]/2);tf.transform.rotation.w=math.cos(dock[2]/2);br=StaticTransformBroadcaster(n);br.sendTransform(tf)
req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
from moveit_msgs.msg import AttachedCollisionObject
attached=AttachedCollisionObject();set_message_fields(attached,attachment);req.scene.robot_state.attached_collision_objects=[attached]
rotation=Rotation.from_euler('z',-dock[2])
for box in json.loads((R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text())['boxes']:
 obj=CollisionObject();obj.id=box['id'];obj.header.frame_id='base_footprint';obj.operation=obj.ADD;obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,box['size'])))];p=Pose();xyz=rotation.apply([box['center'][0]-dock[0],box['center'][1]-dock[1],box['center'][2]]);p.position.x,p.position.y,p.position.z=map(float,xyz);p.orientation.z=math.sin(-dock[2]/2);p.orientation.w=math.cos(dock[2]/2);obj.primitive_poses=[p];req.scene.world.collision_objects.append(obj)
# Preserve other observed pickup objects from the saved planning scene.
# Frame composition uses recorded TF, not simulator ground truth.
import sys,numpy as np
sys.path.insert(0,str(R/'tools'))
from saved_kitchen_attachment import pose_matrix
source_time=int(saved.name.split('_')[2])*1e-9
source_tf=min([v for v in json.load(open(source/'tf_snapshots.json')) if 'map<-base_footprint' in v['transforms']],key=lambda v:abs(v['wall']-source_time))['transforms']['map<-base_footprint']['transform']
old=np.eye(4);old[:3,:3]=Rotation.from_quat([source_tf['rotation'][k] for k in ['x','y','z','w']]).as_matrix();old[:3,3]=[source_tf['translation'][k] for k in 'xyz'];new=np.eye(4);new[:3,:3]=rotation.as_matrix();new[:3,3]=rotation.apply([-dock[0],-dock[1],0.])
for entry in scene['world']['collision_objects']:
 if not entry['id'].startswith('observed_') or entry['id']=='observed_'+cls:continue
 if cls=='mustard_bottle' and entry['id']=='observed_salt_jar':continue
 obj=CollisionObject();set_message_fields(obj,entry);T=new@(old if obj.header.frame_id=='base_footprint' else np.eye(4))@pose_matrix(entry['pose']);obj.header.frame_id='base_footprint';obj.pose.position.x,obj.pose.position.y,obj.pose.position.z=map(float,T[:3,3]);q=Rotation.from_matrix(T[:3,:3]).as_quat();obj.pose.orientation.x,obj.pose.orientation.y,obj.pose.orientation.z,obj.pose.orientation.w=map(float,q);req.scene.world.collision_objects.append(obj)
if cls=='mustard_bottle':
 salt=targets['targets']['stove_left_salt'];origin=salt['object_origin_pose_xyz_rpy'];obj=CollisionObject();obj.id='placed_uncertainty_payload_salt_jar';obj.header.frame_id='base_footprint';obj.operation=obj.ADD;obj.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.12+.04,.026+.05])];pp=Pose();pp.position.x,pp.position.y,pp.position.z=map(float,rotation.apply([origin[0]-dock[0],origin[1]-dock[1],origin[2]]));pp.orientation.w=1.;obj.primitive_poses=[pp];req.scene.world.collision_objects.append(obj)
(out/'scene_input_provenance.json').write_text(json.dumps({'static_geometry':'actual kitchen_scene.json','observed_non_targets_from':str(saved),'source_tf_wall_selected':source_time,'already_placed_salt_uncertainty_included':cls=='mustard_bottle','runtime_truth_used':False},indent=2))
client=n.create_client(ApplyPlanningScene,'/apply_planning_scene');assert client.wait_for_service(timeout_sec=20)
for _ in range(30):rclpy.spin_once(n,timeout_sec=.03)
f=client.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.result().success
bt=out/'plan.xml';bt.write_text('<root BTCPP_format="4"><BehaviorTree ID="CounterPlan"><Sequence><SupportContact enable="true" wheel_floor_only="true" include_caster_floor="true"/><PlanPlace target_pose="{place_pose}" grasp_height_offset=".025" preserve_grip_center="true" transfer_planner="PTP" clearance_retreat="true" retreat_height=".80" transfer_padding=".020" approach_joints="{high}" release_pose="{release}" clearance_pose="{clear}" withdraw_pose="{withdraw}"/></Sequence></BehaviorTree></root>')
bt.write_text(bt.read_text().replace('transfer_planner="PTP"','transfer_planner="'+os.environ.get('COUNTER_TRANSFER_PLANNER','PTP')+'"'))
config=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(mappings={'ros2_control_hardware_type':'mock'}).to_moveit_configs().to_dict();config.update(use_sim_time=False,bt_xml_path=str(bt),continuous_mode=True,continuous_support_id=target['support_id'],continuous_preplacement_clearance=float(target.get('preplacement_bottom_clearance_m',.02)),continuous_counter_withdrawal=float(target.get('withdrawal_m',.18)),continuous_dock_pose=list(map(float,dock)),kitchen_objects_enabled=True,kitchen_target_class=cls,kitchen_grasp_style='side',kitchen_payload_height=spec['height'],kitchen_payload_radius=spec['radius'],kitchen_grasp_height=.025,kitchen_supported_center=target['support_height_m']+spec['height']/2,kitchen_closing_position=spec['closing_position'],kitchen_collision_parts_json=json.dumps(spec['parts']),kitchen_require_upright_payload=True)
params=out/'node.yaml';params.write_text(yaml.safe_dump({'/**':{'ros__parameters':config}}));env=os.environ.copy();env['GRASP_EVIDENCE']=str(out);child=subprocess.Popen(['ros2','run','pick_place_orchestrator','orchestrator_node','--ros-args','--params-file',str(params)],env=env,stdout=(out/'cpp.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
try:
 ac=ActionClient(n,PickPlaceMission,'/pick_place_mission');assert ac.wait_for_server(timeout_sec=20);g=PickPlaceMission.Goal();g.pick_pose.header.frame_id='base_footprint';g.pick_pose.pose.orientation.w=1.;g.place_pose.header.frame_id='base_footprint';v=target['object_origin_pose_xyz_rpy'];xyz=rotation.apply([v[0]-dock[0],v[1]-dock[1],v[2]]);g.place_pose.pose.position.x,g.place_pose.pose.position.y,g.place_pose.pose.position.z=map(float,xyz);g.place_pose.pose.orientation.z=math.sin((v[5]-dock[2])/2);g.place_pose.pose.orientation.w=math.cos((v[5]-dock[2])/2);f=ac.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=10);h=f.result();assert h.accepted;f=h.get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=140);assert f.done();first=message_to_ordereddict(f.result());
 if os.environ.get('COUNTER_REPEAT')=='1':
  again=ac.send_goal_async(g);rclpy.spin_until_future_complete(n,again,timeout_sec=10);second=again.result().get_result_async();rclpy.spin_until_future_complete(n,second,timeout_sec=140);assert second.done();(out/'repeat_engine_result.json').write_text(json.dumps({'first':first,'second':message_to_ordereddict(second.result()),'no_execution':True},indent=2))
 (out/'counter_result.json').write_text(json.dumps({'class':cls,'target':target,'dock':dock,'source_attachment_scene':str(saved),'runtime_truth_used':False,'no_execution':True,'result':message_to_ordereddict(f.result())},indent=2))
finally:
 os.killpg(child.pid,signal.SIGINT)
 try:child.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
 n.destroy_node();rclpy.try_shutdown()
