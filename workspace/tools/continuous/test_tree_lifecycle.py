#!/usr/bin/env python3
"""Construct all real mission BT nodes, but bypass ticking them: NO robot motion.
Sequential action stress with real subscriptions and MoveGroup owners.
"""
import os,json,time,subprocess,signal,xml.etree.ElementTree as ET
from pathlib import Path
import yaml,rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from moveit_configs_utils import MoveItConfigsBuilder
from pick_place_orchestrator.action import PickPlaceMission
from ament_index_python.packages import get_package_share_directory
R=Path(__file__).resolve().parents[2];out=Path(os.environ['PLACE_PROBE_OUTPUT'])
xml=ET.parse(Path(get_package_share_directory('pick_place_orchestrator'))/'behavior_trees/continuous_stove_full.xml')
bt=xml.getroot().find('BehaviorTree');nodes=list(bt);bt.clear();bt.set('ID','LifecycleOnly');fallback=ET.SubElement(bt,'Fallback');ET.SubElement(fallback,'AlwaysSuccess')
for node in nodes:fallback.append(node)
path=out/'no_motion.xml';xml.write(path,encoding='unicode')
config=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(mappings={'ros2_control_hardware_type':'mock'}).to_moveit_configs().to_dict();config.update(use_sim_time=False,bt_xml_path=str(path),continuous_mode=True,kitchen_objects_enabled=True,kitchen_target_class='salt_jar')
params=out/'node.yaml';params.write_text(yaml.safe_dump({'/**':{'ros__parameters':config}}));env=os.environ.copy();env['GRASP_EVIDENCE']=str(out);env['MALLOC_PERTURB_']='165'
child=subprocess.Popen(['ros2','run','pick_place_orchestrator','orchestrator_node','--ros-args','--params-file',str(params)],env=env,stdout=(out/'cpp.log').open('w'),stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();n=rclpy.create_node('bt_lifecycle_no_motion');pub=n.create_publisher(JointState,'/joint_states',10);perception=n.create_publisher(String,'/perception/result',10)
def publish():
 m=JointState();m.header.stamp=n.get_clock().now().to_msg();m.name=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];m.position=[0.,-1.57,1.57,0.,0.,0.];m.velocity=[0.]*6;pub.publish(m);perception.publish(String(data='{"test":"lifecycle-only-no-motion"}'))
n.create_timer(.005,publish);results=[]
def wait(future,seconds):
 stop=time.monotonic()+seconds
 while not future.done() and time.monotonic()<stop:
  assert child.poll() is None,'active orchestrator exit '+str(child.returncode)
  rclpy.spin_once(n,timeout_sec=.01)
 assert future.done(),'action timeout';return future.result()
try:
 ac=ActionClient(n,PickPlaceMission,'/pick_place_mission');assert ac.wait_for_server(timeout_sec=25)
 for i in range(3):
  g=PickPlaceMission.Goal();g.pick_pose.header.frame_id=g.place_pose.header.frame_id='base_footprint';g.pick_pose.pose.orientation.w=g.place_pose.pose.orientation.w=1.
  h=wait(ac.send_goal_async(g),10);assert h.accepted
  result=wait(h.get_result_async(),70);results.append({'cycle':i+1,'success':result.result.success,'reason':result.result.failure_reason});assert result.result.success
  for _ in range(50):rclpy.spin_once(n,timeout_sec=.01)
 (out/'lifecycle_result.json').write_text(json.dumps({'three_cycles_passed':True,'no_motion':True,'all_real_nodes_constructed':True,'results':results},indent=2))
finally:
 (out/'lifecycle_partial.json').write_text(json.dumps({'results':results,'active_returncode':child.poll()},indent=2))
 if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
 try:child.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
 n.destroy_node();rclpy.try_shutdown()
