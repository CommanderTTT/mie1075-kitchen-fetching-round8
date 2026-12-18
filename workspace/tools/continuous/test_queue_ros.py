#!/usr/bin/env python3
"""Real ROS integration test with fake action/scene/clock; NOT robot evidence.
Tests three sequential classes, parameter service acknowledgments, UUID logging,
scene ownership/anchoring and stable waits before any full physical campaign.
"""
import os,json,time,tempfile,threading,sys
from datetime import datetime
from nav2_msgs.srv import GetCostmap
from nav2_msgs.action import BackUp
from sensor_msgs.msg import JointState
from pathlib import Path
R=Path(__file__).resolve().parents[2]
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import TransformStamped,PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from tf2_ros import StaticTransformBroadcaster
from pick_place_orchestrator.action import PickPlaceMission
from perception_stage2.continuous import ContinuousMission
folder=R/'log/continuous_stove_delivery/20261029_011738'/('queue_ros_test_'+datetime.now().strftime('%H%M%S'));folder.mkdir(exist_ok=False);rclpy.init();fake=Node('continuous_test_fake');current={};world={};executed=[];sim=[1.]
def setparams(req,res):
 for p in req.parameters:
  if p.name=='kitchen_target_class':current['class']=p.value.string_value
 res.results=[SetParametersResult(successful=True) for p in req.parameters];return res
fake.create_service(SetParameters,'/pick_place_orchestrator_node/set_parameters',setparams);fake.create_service(SetParameters,'/stage3_laser_docking/set_parameters',setparams)
def scene(req,res):res.scene.world.collision_objects=list(world.values());return res
fake.create_service(GetPlanningScene,'/get_planning_scene',scene);fake.create_service(GetPlanningScene,'/continuous/optimizer_scene_audit',scene)
def apply(req,res):
 for o in req.scene.world.collision_objects:world[o.id]=o
 res.success=True;return res
fake.create_service(ApplyPlanningScene,'/apply_planning_scene',apply)
def costmap(req,res):
 res.map.metadata.size_x=320;res.map.metadata.size_y=240;res.map.metadata.resolution=.05;res.map.metadata.origin.position.x=-8.;res.map.metadata.origin.position.y=-6.;return res
fake.create_service(GetCostmap,'/global_costmap/get_costmap',costmap)
backups=[]
def backup(handle):
 backups.append({'class':current['class'],'distance':handle.request.target.x,'speed':handle.request.speed});handle.succeed();return BackUp.Result(error_code=0)
backup_action=ActionServer(fake,BackUp,'/backup',execute_callback=backup)
def execute(handle):
 c=current['class'];executed.append(c);o=CollisionObject();o.id='payload_'+c;o.header.frame_id='base_footprint';o.pose.orientation.w=1.;o.pose.position.x=.5;o.pose.position.z=.8;o.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.05,.05,.12])];from geometry_msgs.msg import Pose
 p=Pose();p.orientation.w=1.;o.primitive_poses=[p];world[o.id]=o;handle.succeed();return PickPlaceMission.Result(success=True)
action=ActionServer(fake,PickPlaceMission,'/pick_place_mission',execute_callback=execute)
joints=fake.create_publisher(JointState,'/joint_states',10)
clock=fake.create_publisher(Clock,'/clock',10);odom=fake.create_publisher(Odometry,'/odom',10);amcl=fake.create_publisher(PoseWithCovarianceStamped,'/amcl_pose',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));br=StaticTransformBroadcaster(fake);tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_footprint';tf.transform.translation.x=-4.;tf.transform.rotation.w=1.;br.sendTransform(tf)
def tick():
 sim[0]+=.02;c=Clock();c.clock.sec=int(sim[0]);c.clock.nanosec=int((sim[0]%1)*1e9);clock.publish(c);m=Odometry();m.header.stamp=c.clock;odom.publish(m);j=JointState();j.header.stamp=c.clock;j.name=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]+['finger_left_joint','finger_right_joint'];j.position=[0.,-1.5708,1.5708,0.,0.,0.,.06,.06];joints.publish(j)
fake.create_timer(.01,tick);m=PoseWithCovarianceStamped();m.pose.pose.position.x=-4.;m.pose.pose.orientation.w=1.;amcl.publish(m)
# Test-only patch: navigation is deliberately not simulated or claimed.
ContinuousMission.initial_route=lambda self:self.event('mock_initial_route_only',no_navigation_claim=True)
ContinuousMission.return_observation_checkpoint=lambda self,index:self.event('mock_return_observation_only',index=index,no_navigation_claim=True)
node=ContinuousMission.__new__(ContinuousMission)
# Node parameter overrides, without adding a production skip flag.
original=Node.__init__
def init(self,name,*a,**kw):
 if name=='continuous_mission':kw['parameter_overrides']=[Parameter('use_sim_time',value=True),Parameter('targets',value=str(R/'config/continuous_delivery_targets.yaml')),Parameter('evidence_dir',value=str(folder))]
 original(self,name,*a,**kw)
Node.__init__=init
ContinuousMission.__init__(node);Node.__init__=original
executor=MultiThreadedExecutor(num_threads=4);executor.add_node(fake);executor.add_node(node);thread=threading.Thread(target=executor.spin,daemon=True);thread.start();time.sleep(1)
from std_srvs.srv import Trigger
response=node.start(Trigger.Request(),Trigger.Response());deadline=time.monotonic()+100
while not node.finished and time.monotonic()<deadline:time.sleep(.05)
result={'test_kind':'ROS mock integration only, no Gazebo or physical motion','external_request_accepted':response.success,'finished':node.finished,'classes_executed':executed,'anchored_classes':sorted(node.anchor),'expected_ids_present':all('payload_'+c in world for c in executed),'backup_requests':backups,'passed':len(backups)==2 and node.finished and executed==['salt_jar','mustard_bottle','tea_box'] and len(node.anchor)==3};(folder/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));executor.shutdown();node.events.close();node.destroy_node();fake.destroy_node();rclpy.try_shutdown();sys.exit(0 if result['passed'] else 1)
