#!/usr/bin/env python3
"""Plan-only full top-entry release/retreat test from recorded robot feedback."""
import os,json,math,subprocess,signal
from pathlib import Path
from copy import deepcopy
from scipy.spatial.transform import Rotation
import rclpy,yaml
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped,Pose
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.msg import CollisionObject,AttachedCollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from rclpy.action import ActionClient
from pick_place_orchestrator.action import PickPlaceMission
from moveit_configs_utils import MoveItConfigsBuilder
from rosidl_runtime_py.convert import message_to_ordereddict
R=Path(__file__).resolve().parents[1];out=Path(os.environ['PLACE_PROBE_OUTPUT']);cls=os.environ.get('KITCHEN_PROBE_CLASS','salt_jar');spec=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][cls];height=float(os.environ.get('SHORT_GRASP_HEIGHT','0'));source=Path(os.environ.get('SHORT_RELEASE_STATE',str(R/'log/grasp_stage3/runtime/session_20261027_221242_738592')));states=json.load(open(source/'joint_states.json'));initial={'name':[],'position':[]};merged={}
for item in states:merged.update(dict(zip(item['msg']['name'],item['msg']['position'])))

if os.environ.get('SHORT_WRIST1_TURN')=='1':merged['ur5e_wrist_1_joint']+=2*math.pi
initial['name']=list(merged);initial['position']=list(merged.values());rclpy.init();n=rclpy.create_node('short_top_release_plan');pub=n.create_publisher(JointState,'/joint_states',10)
def publish():
 m=JointState();m.header.stamp=n.get_clock().now().to_msg();m.name=initial['name'];m.position=initial['position'];m.velocity=[0.]*len(m.name);pub.publish(m)
n.create_timer(.04,publish);tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_footprint';tf.transform.translation.x=float(os.environ.get('SHORT_DOCK_X','4.5'));tf.transform.translation.y=float(os.environ.get('SHORT_DOCK_Y','-3.24'));tf.transform.rotation.z=-math.sqrt(.5);tf.transform.rotation.w=math.sqrt(.5);
if os.environ.get('SHORT_USE_SOURCE_DOCK')=='1':
 from rosidl_runtime_py.set_message import set_message_fields
 snap=next(x['transforms']['map<-base_footprint'] for x in reversed(json.load(open(source/'tf_snapshots.json'))) if 'map<-base_footprint' in x['transforms']);set_message_fields(tf,snap);tf.header.stamp=n.get_clock().now().to_msg();(out/'source_dock_tf.json').write_text(json.dumps(snap,indent=2))
br=StaticTransformBroadcaster(n);br.sendTransform(tf)
def call(kind,name,q):
 c=n.create_client(kind,name);assert c.wait_for_service(timeout_sec=12);f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=12);assert f.done();return f.result()
req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
for b in json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))['boxes']:
 co=CollisionObject();co.id=b['id'];co.header.frame_id='map';co.operation=co.ADD;co.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=b['size'])];p=Pose();p.position.x,p.position.y,p.position.z=map(float,b['center']);p.orientation.w=1.;co.primitive_poses=[p];req.scene.world.collision_objects.append(co)
a=AttachedCollisionObject();a.link_name='ur5e_tool0';a.touch_links=['finger_left','finger_right','ur5e_tool0','ur5e_flange'];a.object.id='target_payload';a.object.header.frame_id=a.link_name;a.object.operation=CollisionObject.ADD;a.object.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[spec['width'],spec['depth'],spec['height']])] if spec.get('shape')=='box' else [SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[spec['height'],spec['radius']])];p=Pose();p.position.x=height;p.position.z=.055;values=dict(zip(initial['name'],initial['position']));p.position.y=(values['finger_left_joint']-values['finger_right_joint'])/2;p.orientation.y=-math.sqrt(.5);p.orientation.w=math.sqrt(.5);a.object.primitive_poses=[p];
if os.environ.get('SHORT_PRECISE_GEOMETRY')=='1':
 a.object.pose=p;a.object.primitives=[];a.object.primitive_poses=[];a.object.subframe_names=['class_origin'];identity=Pose();identity.orientation.w=1.;a.object.subframe_poses=[identity]
 for part in spec['parts']:
  a.object.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[part['width'],part['depth'],part['height']]) if part['kind']=='box' else SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[part['height'],part['radius']]));local=Pose();local.position.z=part['bottom']+part['height']/2-spec['height']/2;local.orientation.w=1.;a.object.primitive_poses.append(local)
if spec.get('shape')=='box':
 from saved_kitchen_attachment import saved_attachment
 from rosidl_runtime_py.set_message import set_message_fields
 recorded,attachment_source=saved_attachment(source);a=AttachedCollisionObject();set_message_fields(a,recorded)
 (out/'attachment_provenance.json').write_text(json.dumps({'source':attachment_source,'policy':'exact saved perception/FK MoveIt transform; no ground truth'},indent=2))
req.scene.robot_state.attached_collision_objects=[a]
for _ in range(20):rclpy.spin_once(n,timeout_sec=.05)
assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
from moveit_msgs.srv import GetPlanningScene
counts={}
for flag in [2,6]:
 query=GetPlanningScene.Request();query.components.components=flag;reply=call(GetPlanningScene,'/get_planning_scene',query);counts[str(flag)]=len(reply.scene.robot_state.attached_collision_objects)
(out/'scene_component_flag_probe.json').write_text(json.dumps({'attached_counts':counts,'ROBOT_STATE':2,'ROBOT_STATE_PLUS_ATTACHED':6,'ground_truth_used':False},indent=2))
bt=out/'plan_release.xml';bt.write_text('<root BTCPP_format="4"><BehaviorTree ID="TopRelease"><Sequence><SupportContact enable="true" wheel_floor_only="true"/><PlanPlace target_pose="{place_pose}" grasp_height_offset="'+str(height)+'" preserve_grip_center="true" transfer_planner="LIN" clearance_retreat="true" retreat_height=".80" transfer_padding=".020" approach_joints="{high}" release_pose="{release}" clearance_pose="{clear}" withdraw_pose="{withdraw}"/></Sequence></BehaviorTree></root>')
bt.write_text(bt.read_text().replace('transfer_planner="LIN"','transfer_planner="'+os.environ.get('SHORT_TRANSFER_PLANNER','LIN')+'"'))
config=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(mappings={'ros2_control_hardware_type':'mock'}).to_moveit_configs().to_dict();config.update(kitchen_payload_shape=spec.get('shape','cylinder'),kitchen_payload_width=spec.get('width',.05),kitchen_payload_depth=spec.get('depth',.04),kitchen_require_upright_payload=os.environ.get('SHORT_UPRIGHT')=='1',use_sim_time=False,bt_xml_path=str(bt),kitchen_objects_enabled=True,kitchen_target_class=cls,kitchen_grasp_style='side',kitchen_payload_height=spec['height'],kitchen_payload_radius=spec['radius'],kitchen_grasp_height=height,kitchen_supported_center=.38+spec['height']/2,kitchen_closing_position=spec['closing_position']);
if os.environ.get('SHORT_RELEASE_SEED'):config['kitchen_release_seed']=json.load(open(R/os.environ['SHORT_RELEASE_SEED']))['joints']

if os.environ.get('SHORT_PRECISE_GEOMETRY')=='1':config['kitchen_collision_parts_json']=json.dumps(spec['parts'])
params=out/'node.yaml';params.write_text(yaml.safe_dump({'/**':{'ros__parameters':config}}));env=os.environ.copy();env['GRASP_EVIDENCE']=str(out);child=subprocess.Popen(['ros2','run','pick_place_orchestrator','orchestrator_node','--ros-args','--params-file',str(params)],env=env,stdout=(out/'cpp.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
try:
 client=ActionClient(n,PickPlaceMission,'/pick_place_mission');assert client.wait_for_server(timeout_sec=15);goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='map';goal.pick_pose.pose.orientation.w=1.;goal.place_pose.header.frame_id='map';goal.place_pose.pose.position.x=float(os.environ.get('SHORT_PLACE_X','4.5'));goal.place_pose.pose.position.y=float(os.environ.get('SHORT_PLACE_Y','-3.85'));goal.place_pose.pose.position.z=.38+spec['height']/2;goal.place_pose.pose.orientation.z=math.sin(float(os.environ.get('SHORT_PLACE_YAW',str(math.pi/2)))/2);goal.place_pose.pose.orientation.w=math.cos(float(os.environ.get('SHORT_PLACE_YAW',str(math.pi/2)))/2);orientation=Rotation.from_euler('xyz',[float(os.environ.get('SHORT_PLACE_ROLL','0')),float(os.environ.get('SHORT_PLACE_PITCH','0')),float(os.environ.get('SHORT_PLACE_YAW',str(math.pi/2)))]).as_quat();goal.place_pose.pose.orientation.x,goal.place_pose.pose.orientation.y,goal.place_pose.pose.orientation.z,goal.place_pose.pose.orientation.w=map(float,orientation);f=client.send_goal_async(goal);rclpy.spin_until_future_complete(n,f,timeout_sec=5);h=f.result();f=h.get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=140);assert f.done();(out/'release_result.json').write_text(json.dumps({'class':cls,'source_joint_state':str(source),'result':message_to_ordereddict(f.result()),'no_execution':True},indent=2)+'\n')
finally:
 os.killpg(child.pid,signal.SIGINT)
 try:child.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=2)
 n.destroy_node();rclpy.try_shutdown()
