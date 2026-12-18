#!/usr/bin/env python3
"""Test driver: perception request + explicitly selected BT; Gazebo truth only logs.
This evaluator never supplies object coordinates to the mission.
"""
import os,json,time,threading,subprocess,math
from stage3_durable_evidence import Journal,RecordedList,atomic_json
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from control_msgs.msg import JointTrajectoryControllerState
from moveit_msgs.msg import RobotTrajectory,DisplayTrajectory
from rosgraph_msgs.msg import Clock
from pick_place_orchestrator.action import PickPlaceMission
from nav2_msgs.action import NavigateToPose
from nav2_msgs.action._navigate_to_pose import NavigateToPose_FeedbackMessage
from nav_msgs.msg import Odometry,OccupancyGrid
from lifecycle_msgs.srv import GetState,ChangeState
from lifecycle_msgs.msg import Transition,State
from geometry_msgs.msg import PoseWithCovarianceStamped
from moveit_msgs.srv import GetPlanningScene
from rosidl_runtime_py.convert import message_to_ordereddict
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.image_pb2 import Image
import numpy as np,cv2
from google.protobuf.json_format import MessageToDict
from tf2_ros import Buffer,TransformListener
from sensor_msgs.msg import LaserScan
rclpy.init();n=rclpy.create_node('stage3_evidence',parameter_overrides=[Parameter('use_sim_time',value=True)])
folder=Path(os.environ['GRASP_EVIDENCE']);records=[];poses=[];contacts=[];joints=[];controller=[];planned=[];executed=[];execution=[];gripper=[];clock=[];accepted=[];feedback=[];latest={};start=time.monotonic();lock=threading.Lock()
journal=Journal(folder/'journal')
for variable,stream in [('records','perception'),('poses','poses_ground_truth'),('contacts','contacts'),('joints','joint_states'),('controller','controller_states'),('planned','preflight_trajectories'),('executed','display_trajectories'),('execution','execution_trajectories'),('gripper','gripper_states'),('clock','clock'),('accepted','accepted_targets'),('feedback','feedback')]:globals()[variable]=RecordedList(journal,stream)
requests=RecordedList(journal,'target_requests');gui_audit=RecordedList(journal,'gui_visibility_audit')
native_counter=None
if os.environ.get('GRASP_SENSOR_COUNTER')=='1':native_counter=subprocess.Popen([str(Path(__file__).resolve().parents[1]/'build/stage4_timing/stage4_sensor_counter'),str(folder/'native_sensor_rates.json')],stdout=(folder/'native_counter.log').open('w'),stderr=subprocess.STDOUT)
n.create_subscription(String,'/perception/request',lambda m:requests.append({'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'requested_class':m.data}),10)
tf_buffer=Buffer();tf_listener=TransformListener(tf_buffer,n);tf_records=RecordedList(journal,'tf_snapshots');scans=RecordedList(journal,'laser_scans')
def snapshots():
 row={'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'transforms':{}}
 for parent,child in [('map','base_footprint'),('map','odom'),('odom','base_footprint'),('base_footprint','front_laser_link'),('base_footprint','ur5e_tool0')]:
  try:row['transforms'][parent+'<-'+child]=message_to_ordereddict(tf_buffer.lookup_transform(parent,child,rclpy.time.Time()))
  except Exception:pass
 if row['transforms']:tf_records.append(row)
n.create_timer(.2,snapshots)
def record_scan(m):
 if not scans or time.monotonic()-scans[-1]['wall']>.3:scans.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m)})
n.create_subscription(LaserScan,'/scan',record_scan,qos_profile_sensor_data)
def record_perception(m):
 try:d=json.loads(m.data);records.append(d);latest.clear();latest.update(d)
 except (ValueError,TypeError):pass
def record_joint(m):
 if not joints or time.monotonic()-joints[-1]['wall']>.1:joints.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m)})
def record_controller(m):
 if not controller or time.monotonic()-controller[-1]['wall']>.1:controller.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m)})
def pose_cb(msg):
 try:
  d=MessageToDict(msg,preserving_proto_field_name=True)
  selected=[p for p in d.get('pose',[]) if p.get('name') in ['workpiece','mobile_manipulator']]
  with lock:
   if selected and (not poses or time.monotonic()-poses[-1]['wall']>.05):poses.append({'wall':time.monotonic(),'header':d.get('header',{}),'data':selected})
 except Exception as e:
  if not (folder/'pose_observer_error.txt').exists():(folder/'pose_observer_error.txt').write_text(type(e).__name__+': '+str(e))
def contacts_cb(msg):
 try:
  d=MessageToDict(msg,preserving_proto_field_name=True)
  with lock:
   if d.get('contact') and (not contacts or time.monotonic()-contacts[-1]['wall']>.05):contacts.append({'wall':time.monotonic(),'data':d})
 except Exception as e:
  if not (folder/'contact_observer_error.txt').exists():(folder/'contact_observer_error.txt').write_text(type(e).__name__+': '+str(e))
last_image=[0.];last_place_image=[0.]
def place_image(msg):
 if time.monotonic()-last_place_image[0]<1:return
 try:
  im=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3);directory=folder/'delivery_images';directory.mkdir(exist_ok=True);cv2.imwrite(str(directory/(str(time.monotonic())+'.png')),cv2.cvtColor(im,cv2.COLOR_RGB2BGR));last_place_image[0]=time.monotonic()
 except Exception:pass
def scene_image(msg):
 if time.monotonic()-last_image[0]<1:return
 try:
  image=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
  image=cv2.cvtColor(image,cv2.COLOR_RGB2BGR)
  directory=folder/'pickup_images';directory.mkdir(exist_ok=True);cv2.imwrite(str(directory/(str(time.monotonic())+'.png')),image);last_image[0]=time.monotonic()
 except Exception as e:
  if not (folder/'image_observer_error.txt').exists():(folder/'image_observer_error.txt').write_text(type(e).__name__+': '+str(e))
gz=GzNode();gz.subscribe(Image,'/place_camera/image',place_image);gz.subscribe(Image,'/pick_camera/image',scene_image);gz.subscribe(Pose_V,'/world/simple_maze/pose/info',pose_cb);gz.subscribe(Contacts,'/stage3/object_contacts',contacts_cb);gz.subscribe(Contacts,'/stage3/object_contacts/contacts',contacts_cb);gz.subscribe(Contacts,'/world/simple_maze/model/workpiece/link/link/sensor/stage3_contact/contact',contacts_cb)
n.create_subscription(String,'/perception/result',record_perception,10)
n.create_subscription(JointState,'/joint_states',record_joint,qos_profile_sensor_data)
n.create_subscription(JointTrajectoryControllerState,'/joint_trajectory_controller/controller_state',record_controller,qos_profile_sensor_data)
n.create_subscription(RobotTrajectory,'/stage3/preflight_trajectory',lambda m:planned.append(message_to_ordereddict(m)),10)
n.create_subscription(RobotTrajectory,'/stage3/execution_trajectory',lambda m:execution.append(message_to_ordereddict(m)),10)
n.create_subscription(JointTrajectoryControllerState,'/gripper_controller/controller_state',lambda m:gripper.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m)}) if not gripper or time.monotonic()-gripper[-1]['wall']>.1 else None,qos_profile_sensor_data)
n.create_subscription(DisplayTrajectory,'/display_planned_path',lambda m:executed.append(message_to_ordereddict(m)),10)
n.create_subscription(PoseStamped,'/stage3/accepted_target',lambda m:accepted.append(message_to_ordereddict(m)),10)
n.create_subscription(Clock,'/clock',lambda m:clock.append([time.monotonic(),m.clock.sec+m.clock.nanosec*1e-9]),10)
odom=RecordedList(journal,'odom');amcl=RecordedList(journal,'amcl_pose');nav_feedback=RecordedList(journal,'nav_feedback');scene_futures={};scene_client=n.create_client(GetPlanningScene,'/get_planning_scene')
n.create_subscription(Odometry,'/odom',lambda m:odom.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m)}) if not odom or time.monotonic()-odom[-1]['wall']>.1 else None,qos_profile_sensor_data)
n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:amcl.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m)}),10)
n.create_subscription(NavigateToPose_FeedbackMessage,'/navigate_to_pose/_action/feedback',lambda m:nav_feedback.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m)}) if not nav_feedback or time.monotonic()-nav_feedback[-1]['wall']>.1 else None,10)
focused=os.environ.get('GRASP_FOCUSED_RELEASE')=='1'
gui_requested=(focused and os.environ.get('GRASP_HEADLESS')!='1') or os.environ.get('GRASP_GUI')=='1'
integrated=os.environ.get('GRASP_INTEGRATED')=='1'
gui_checked=False;close_view=False;no_mission=os.environ.get('GRASP_NO_MISSION')=='1';last_sync=0.;last_audit=0.;startup_good_since=None;startup_checks={}
navclient=ActionClient(n,NavigateToPose,'/navigate_to_pose')
# An action server alone does not establish map readiness. A rare DDS response
# timeout left the task's map server configured but inactive. Recover only that
# state through its supported lifecycle API, after discovery has settled.
map_seen=None;startup_events=[];state_future=None;activation_future=None;next_startup_check=0.
def map_ready(message):
 global map_seen
 if message.data and map_seen is None:map_seen=time.monotonic()
n.create_subscription(OccupancyGrid,'/map',map_ready,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
map_state=n.create_client(GetState,'/map_server/get_state');map_change=n.create_client(ChangeState,'/map_server/change_state')
client=ActionClient(n,PickPlaceMission,'/pick_place_mission');sent=False;goal_future=None;result_future=None;outcome=None;finished_at=None;finished_sim=None;last_progress=0.
readiness_future=None;readiness_scene_ok=False;evaluation_ready=False;next_readiness=0.
amcl_state_client=n.create_client(GetState,'/amcl/get_state');amcl_change_client=n.create_client(ChangeState,'/amcl/change_state');amcl_query=None;amcl_activate=None;amcl_next=0.;amcl_attempts=0
try:
 while time.monotonic()-start<float(os.environ.get('GRASP_SECONDS','100'))+5:
  rclpy.spin_once(n,timeout_sec=.05)
  if gui_requested and not gui_checked and time.monotonic()-start>20:
   result=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True,timeout=3)
   matches=[line.strip() for line in result.stdout.splitlines() if 'Gazebo' in line]
   if matches:
    window=matches[0].split()[0];detail=subprocess.run(['xwininfo','-id',window],capture_output=True,text=True,timeout=3).stdout
    if 'IsViewable' in detail:
     (folder/'gui_window.json').write_text(json.dumps({'wall':time.monotonic(),'window':matches[0],'viewable':True,'display':os.environ.get('DISPLAY')},indent=2));gui_checked=True
  if focused and gui_requested and feedback and not close_view and feedback[-1]['msg'].get('current_step')=='EXECUTE_PLACE':
   from gz.msgs10.pose_pb2 import Pose as GzPose
   from gz.msgs10.boolean_pb2 import Boolean
   pose=GzPose();pose.position.x,pose.position.y,pose.position.z=6.2,-5.9,1.9;pitch=.43;yaw=2.25
   pose.orientation.x=-math.sin(yaw/2)*math.sin(pitch/2);pose.orientation.y=math.cos(yaw/2)*math.sin(pitch/2);pose.orientation.z=math.sin(yaw/2)*math.cos(pitch/2);pose.orientation.w=math.cos(yaw/2)*math.cos(pitch/2)
   ok,reply=gz.request('/gui/move_to/pose',pose,GzPose,Boolean,1500);(folder/'view_state.json').write_text(json.dumps({'view':'delivery_closeup','accepted':ok and reply is not None and reply.data}));close_view=True
  if feedback:
   step=feedback[-1]['msg']['current_step']
   if step in ['PREPARE_PLACE','REFRESH_PAYLOAD','VERIFY_HIGH_PAYLOAD','EXECUTE_PLACE','STOW_ARM_PLACE','REFRESH_SUPPORTED_PAYLOAD','DETACH_PAYLOAD','CLEAR_RELEASE','RETREAT_PLACE'] and step not in scene_futures and scene_client.service_is_ready():
    request=GetPlanningScene.Request();request.components.components=1023;scene_futures[step]=(scene_client.call_async(request),False)
  for step,(future,saved) in list(scene_futures.items()):
   if future.done() and not saved:
    (folder/('planning_scene_'+step+'.json')).write_text(json.dumps({'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'response':message_to_ordereddict(future.result())},indent=2));scene_futures[step]=(future,True)
  if feedback and time.monotonic()-last_progress>1:
   atomic_json(folder/'progress.json',{'sim':n.get_clock().now().nanoseconds*1e-9,'feedback':feedback[-1],'finished_sim':finished_sim});last_progress=time.monotonic()
  if time.monotonic()-start>10 and not (folder/'gazebo_topics.json').exists():
   (folder/'gazebo_topics.json').write_text(json.dumps(gz.topic_list(),indent=2))
  if integrated and map_seen is None and time.monotonic()-start>30:
   if activation_future is not None and activation_future.done():
    startup_events.append({'wall':time.monotonic(),'activate_response':message_to_ordereddict(activation_future.result())});activation_future=None;next_startup_check=time.monotonic()+2
   elif state_future is not None and state_future.done():
    response=state_future.result();startup_events.append({'wall':time.monotonic(),'map_server_state':message_to_ordereddict(response)});state_future=None;next_startup_check=time.monotonic()+2
    if response.current_state.id==State.PRIMARY_STATE_INACTIVE and map_change.service_is_ready():
     request=ChangeState.Request();request.transition.id=Transition.TRANSITION_ACTIVATE;activation_future=map_change.call_async(request)
   elif state_future is None and activation_future is None and map_state.service_is_ready() and time.monotonic()>next_startup_check:state_future=map_state.call_async(GetState.Request())
  if time.monotonic()-last_sync>1:
   journal.sync();atomic_json(folder/'journal_checkpoint.json',{'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'goal_sent':sent,'last_feedback':feedback[-1] if feedback else None,'counts':{k:len(v) for k,v in [('poses',poses),('contacts',contacts),('joints',joints),('clock',clock),('feedback',feedback)]}});last_sync=time.monotonic()
  if gui_checked and time.monotonic()-last_audit>5:
   window=json.loads((folder/'gui_window.json').read_text())['window'].split()[0];view=subprocess.run(['xwininfo','-id',window],capture_output=True,text=True,timeout=3);gui_audit.append({'wall':time.monotonic(),'window':window,'viewable':'IsViewable' in view.stdout,'command_returncode':view.returncode});atomic_json(folder/'gui_visibility_audit.json',gui_audit);last_audit=time.monotonic()
  if no_mission:
   names={name for row in joints[-30:] for name in row['msg']['name']};transforms=tf_records[-1]['transforms'] if tf_records else {}
   startup_checks={'gui':gui_checked,'moveit_scene_service':scene_client.service_is_ready(),'mission_server':client.server_is_ready(),'nav_server':navclient.server_is_ready(),'map':map_seen is not None,'arm_and_finger_joints':all(x in names for x in ['ur5e_shoulder_pan_joint','ur5e_wrist_3_joint','finger_left_joint','finger_right_joint']),'tf_map_base':'map<-base_footprint' in transforms,'tf_base_tool':'base_footprint<-ur5e_tool0' in transforms,'clock_samples':len(clock)>20,'continuous_journal':len(poses)>20 and len(joints)>20}
   atomic_json(folder/'startup_checks.json',{'checks':startup_checks,'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'goal_sent':sent})
   if all(startup_checks.values()):
    if startup_good_since is None:startup_good_since=time.monotonic()
    if time.monotonic()-startup_good_since>10:
     outcome={'startup_only':True,'passed':True,'checks':startup_checks};finished_at=time.monotonic();finished_sim=n.get_clock().now().nanoseconds*1e-9;break
   else:startup_good_since=None
   if time.monotonic()-start>85:outcome={'startup_only':True,'passed':False,'checks':startup_checks};break
  # Recover ONLY an explicitly observed configured/inactive AMCL after normal
  # autostart/discovery had30wall seconds. No live task or state reset occurs.
  if not sent and time.monotonic()-start>30:
   if amcl_activate is not None and amcl_activate.done():
    startup_events.append({'wall':time.monotonic(),'amcl_activate_response':message_to_ordereddict(amcl_activate.result())});amcl_activate=None;amcl_next=time.monotonic()+3
   elif amcl_query is not None and amcl_query.done():
    response=amcl_query.result();startup_events.append({'wall':time.monotonic(),'amcl_state':message_to_ordereddict(response)});amcl_query=None;amcl_next=time.monotonic()+3
    if response.current_state.id==State.PRIMARY_STATE_INACTIVE and amcl_attempts<2 and amcl_change_client.service_is_ready():
     request=ChangeState.Request();request.transition.id=Transition.TRANSITION_ACTIVATE;amcl_activate=amcl_change_client.call_async(request);amcl_attempts+=1
   elif amcl_query is None and amcl_activate is None and amcl_state_client.service_is_ready() and time.monotonic()>amcl_next:amcl_query=amcl_state_client.call_async(GetState.Request())
  # Evidence readiness only; mission controller, target inference and physics unchanged.
  if integrated and not sent:
   if readiness_future is not None and readiness_future.done():
    response=readiness_future.result();ids=[x.id for x in response.scene.world.collision_objects];readiness_scene_ok='kitchen_floor' in ids and len(ids)>=78;atomic_json(folder/'evaluation_start_scene.json',message_to_ordereddict(response));readiness_future=None;next_readiness=time.monotonic()+1
   if not readiness_scene_ok and readiness_future is None and scene_client.service_is_ready() and time.monotonic()>next_readiness:
    request=GetPlanningScene.Request();request.components.components=1023;readiness_future=scene_client.call_async(request)
   names_seen={name for row in joints[-30:] for name in row['msg']['name']};transforms=tf_records[-1]['transforms'] if tf_records else {};evaluation_checks={'joint_names':all(x in names_seen for x in ['ur5e_shoulder_pan_joint','ur5e_wrist_3_joint','finger_left_joint','finger_right_joint']),'arm_controller_stream':bool(controller),'gripper_controller_stream':bool(gripper),'map':map_seen is not None,'amcl':bool(amcl),'tf_map_base':'map<-base_footprint' in transforms,'tf_base_tool':'base_footprint<-ur5e_tool0' in transforms,'planning_scene':readiness_scene_ok,'rgbd_stream':bool(records),'physical_evidence_entities':bool(poses),'clock':len(clock)>20};evaluation_ready=all(evaluation_checks.values());atomic_json(folder/'evaluation_readiness.json',{'checks':evaluation_checks,'ready':evaluation_ready,'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9})
  # First request uses only a valid coarse action frame. The BT overwrites pick
  # pose from live perception; no manifest or Gazebo coordinates are read here.
  if not no_mission and not sent and time.monotonic()-start>(40 if focused else (35 if integrated else 15)) and (navclient.server_is_ready() and map_seen is not None and time.monotonic()-map_seen>1 and (not gui_requested or gui_checked) if integrated else ((not gui_requested or gui_checked) if focused else (latest.get('success') and (not gui_requested or gui_checked)))) and client.server_is_ready() and len(joints)>20 and evaluation_ready:
   goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='base_link';goal.pick_pose.pose.orientation.w=1.
   if integrated or focused:
    # Coarse pickup area is only a routing hint; BT replaces it with live RGB-D.
    goal.pick_pose.header.frame_id='map';goal.pick_pose.pose.position.x=4.5;goal.pick_pose.pose.position.y=4.;goal.pick_pose.pose.position.z=.8
    goal.place_pose.header.frame_id='map';goal.place_pose.pose.position.x=4.5;goal.place_pose.pose.position.y=-4.;goal.place_pose.pose.position.z=.58;goal.place_pose.pose.orientation.w=1.
   if os.environ.get('GRASP_TRANSIT_TEST')=='1':goal.place_pose.pose.position.x=4.5;goal.place_pose.pose.position.y=2.2;goal.place_pose.pose.position.z=0.;goal.place_pose.pose.orientation.z=math.sqrt(.5);goal.place_pose.pose.orientation.w=math.sqrt(.5)
   goal_future=client.send_goal_async(goal,feedback_callback=lambda m:feedback.append({'wall':time.monotonic(),'msg':message_to_ordereddict(m.feedback)}));sent=True
  if not no_mission and not sent and time.monotonic()-start>(80 if integrated or focused else 35):
   outcome={'accepted':False,'reason':('startup not ready: navigation/map/joint state' if integrated else 'no valid perception before deadline')};break
  if goal_future and goal_future.done() and result_future is None:
   handle=goal_future.result()
   if handle.accepted:result_future=handle.get_result_async()
   else:outcome={'accepted':False};break
  if result_future and result_future.done() and finished_at is None:outcome=message_to_ordereddict(result_future.result());finished_at=time.monotonic();finished_sim=n.get_clock().now().nanoseconds*1e-9;atomic_json(folder/'mission_action_result.json',{'result':outcome,'finished_wall':finished_at,'finished_sim':finished_sim})
  if finished_at is not None and time.monotonic()-finished_at>5 and n.get_clock().now().nanoseconds*1e-9-finished_sim>=(float(os.environ.get('GRASP_SETTLE_SIM_SECONDS','0')) if outcome.get('result',{}).get('success') else 0):break
except KeyboardInterrupt:pass
finally:
 if native_counter is not None:
  native_counter.send_signal(__import__('signal').SIGINT)
  try:native_counter.wait(timeout=8)
  except subprocess.TimeoutExpired:native_counter.terminate();native_counter.wait(timeout=4)
 journal.sync()
 (folder/'startup_readiness.json').write_text(json.dumps({'map_received_wall':map_seen,'lifecycle_recovery_events':startup_events,'goal_sent':sent},indent=2))
 for name,data in [('odom',odom),('amcl_pose',amcl),('nav_feedback',nav_feedback),('tf_snapshots',tf_records),('laser_scans',scans),('perception',records),('poses_ground_truth',poses),('contacts',contacts),('joint_states',joints),('controller_states',controller),('preflight_trajectories',planned),('display_trajectories',executed),('execution_trajectories',execution),('gripper_states',gripper),('accepted_targets',accepted),('clock',clock),('feedback',feedback),('target_requests',requests),('gui_visibility_audit',gui_audit),('outcome',{'goal_sent':sent,'result':outcome,'finished_wall':finished_at,'finished_sim':finished_sim})]:
  atomic_json(folder/(name+'.json'),data)
 journal.sync()
 n.destroy_node();rclpy.try_shutdown()
