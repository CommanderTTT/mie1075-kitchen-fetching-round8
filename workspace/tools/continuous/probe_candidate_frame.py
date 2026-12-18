#!/usr/bin/env python3
"""Actual optimizer A/B on saved scene, no Gazebo, execution or truth inputs.
Known static navigation map is used, not a claim of exact live inflation.
"""
import os,json,time,threading,subprocess,signal,copy,yaml,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import OccupancyGrid
from tf2_ros import TransformBroadcaster
from rosidl_runtime_py.set_message import set_message_fields
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene
from base_placement_optimizer.action import OptimizePlacement
from moveit_configs_utils import MoveItConfigsBuilder
R=Path(__file__).resolve().parents[2];out=Path(os.environ['PLACE_PROBE_OUTPUT']);mode=os.environ.get('CANDIDATE_REFRAME','0')=='1';raw=Path(json.loads((R/'log/continuous_stove_delivery/20261029_011738/P14_two_item_continuity/session.json').read_text())['session']);rclpy.init();n=Node('saved_candidate_frame_probe');rows=[json.loads(x) for x in (raw/'continuous_journal/tf_snapshots.jsonl').read_text().splitlines()];scene_file=sorted(raw.glob('native_check_*_scene.yaml'),key=lambda p:int(p.name.split('_')[2]))[-1];wall=int(scene_file.name.split('_')[2])*1e-9;old=min(rows,key=lambda r:abs(r['wall']-wall))['transforms']['map<-base_footprint']['transform'];new=rows[-1]['transforms']['map<-base_footprint']['transform']
def matrix(t):
 m=np.eye(4);m[:3,:3]=Rotation.from_quat([t['rotation'][k] for k in ['x','y','z','w']]).as_matrix();m[:3,3]=[t['translation'][k] for k in 'xyz'];return m
A=matrix(old);B=matrix(new);delta=np.linalg.inv(B)@A;scene=PlanningScene();set_message_fields(scene,yaml.safe_load(scene_file.read_text()));scene.is_diff=True;scene.robot_state.is_diff=True;assert not scene.robot_state.attached_collision_objects
for obj in scene.world.collision_objects:
 pose=obj.pose;m=np.eye(4);m[:3,3]=[pose.position.x,pose.position.y,pose.position.z];m[:3,:3]=Rotation.from_quat([pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w]).as_matrix();m=delta@m;pose.position.x,pose.position.y,pose.position.z=map(float,m[:3,3]);pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=map(float,Rotation.from_matrix(m[:3,:3]).as_quat());obj.header.frame_id='base_footprint'
# Preserve the production50mm lateral/20mm vertical placed occupancy envelope.
salt=next(o for o in scene.world.collision_objects if o.id=='payload_salt_jar');env=copy.deepcopy(salt);env.id='placed_uncertainty_payload_salt_jar'
for p in env.primitives:
 if p.type==p.CYLINDER:p.dimensions=[p.dimensions[0]+.04,p.dimensions[1]+.05]
 elif p.type==p.BOX:p.dimensions=[p.dimensions[0]+.10,p.dimensions[1]+.10,p.dimensions[2]+.04]
scene.world.collision_objects.append(env)
cfg=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(mappings={'ros2_control_hardware_type':'mock'}).to_moveit_configs().to_dict();cfg.update(use_sim_time=False,continuous_scene_audit=True,continuous_candidate_scene_transform=mode,reach_radius=.82,angular_samples=24,ik_timeout=.05);params=out/'optimizer.yaml';params.write_text(yaml.safe_dump({'/**':{'ros__parameters':cfg}}));process=subprocess.Popen(['ros2','run','base_placement_optimizer','optimizer_node_exe','--ros-args','--params-file',str(params),'-r','/planning_scene:=/monitored_planning_scene'],stdout=(out/'optimizer.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
br=TransformBroadcaster(n);joint=n.create_publisher(JointState,'/joint_states',10);costmap=n.create_publisher(OccupancyGrid,'/global_costmap/costmap',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
from PIL import Image
from ament_index_python.packages import get_package_share_directory
path=Path(get_package_share_directory('mobile_manipulator_gazebo'))/'config/kitchen_stage1.yaml';mapcfg=yaml.safe_load(path.read_text());image=np.array(Image.open(path.parent/mapcfg['image']).convert('L'))[::-1];mapmsg=OccupancyGrid();mapmsg.header.frame_id='map';mapmsg.info.resolution=mapcfg['resolution'];mapmsg.info.width=image.shape[1];mapmsg.info.height=image.shape[0];mapmsg.info.origin.position.x,mapmsg.info.origin.position.y,_=map(float,mapcfg['origin']);mapmsg.info.origin.orientation.w=1.;mapmsg.data=np.where(image<85,100,np.where(image>205,0,-1)).astype(np.int8).ravel().tolist();costmap.publish(mapmsg)
def tick():
 t=TransformStamped();t.header.stamp=n.get_clock().now().to_msg();t.header.frame_id='map';t.child_frame_id='base_footprint';set_message_fields(t.transform,new);br.sendTransform(t);j=JointState();j.header.stamp=t.header.stamp;j.name=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]+['finger_left_joint','finger_right_joint'];j.position=[0.,-1.5708,1.5708,0.,0.,0.,.06,.06];joint.publish(j)
n.create_timer(.05,tick);executor=MultiThreadedExecutor(num_threads=2);executor.add_node(n);threading.Thread(target=executor.spin,daemon=True).start()
def wait(f,sec=15):
 end=time.monotonic()+sec
 while not f.done() and time.monotonic()<end:time.sleep(.03)
 assert f.done(),'probe future timed out';return f.result()
try:
 client=n.create_client(ApplyPlanningScene,'/apply_planning_scene');assert client.wait_for_service(timeout_sec=15);req=ApplyPlanningScene.Request();req.scene=scene;assert wait(client.call_async(req)).success;time.sleep(1);action=ActionClient(n,OptimizePlacement,'/optimize_placement');assert action.wait_for_server(timeout_sec=10);goal=OptimizePlacement.Goal();goal.target_pose.header.frame_id='map';goal.target_pose.header.stamp=n.get_clock().now().to_msg();goal.target_pose.pose.position.x=4.5;goal.target_pose.pose.position.y=4.;goal.target_pose.pose.position.z=.8;goal.target_pose.pose.orientation.w=1.;start=time.monotonic();handle=wait(action.send_goal_async(goal));assert handle.accepted;result=wait(handle.get_result_async(),25);from rosidl_runtime_py.convert import message_to_ordereddict
 report={'reframed_private_candidate_scene':mode,'source_scene':str(scene_file),'actual_saved_base_tf':new,'world_objects':len(scene.world.collision_objects),'result':message_to_ordereddict(result.result),'status':result.status,'wall_s':time.monotonic()-start,'no_execution':True,'costmap_scope':'same known static navigation map both arms; no claim of live inflation equivalence'};(out/'candidate_frame_result.json').write_text(json.dumps(report,indent=2));print(report)
finally:
 os.killpg(process.pid,signal.SIGINT)
 try:process.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
 executor.shutdown();n.destroy_node();rclpy.try_shutdown()
