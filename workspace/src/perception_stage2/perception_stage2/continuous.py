"""Optional sequential mission supervisor. No simulator-truth dependency.
One external request, one server, timestamped perception in the existing BT.
Placed geometry is anchored using measured TF and the existing estimated
attachment/release model. It is not a claim of observed post-release pose.
"""
import copy,itertools,json,math,os,threading,time,uuid,hashlib
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rclpy.serialization import serialize_message
from std_srvs.srv import Trigger, Empty
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from nav2_msgs.action import BackUp
from nav2_msgs.srv import GetCostmap
from geometry_msgs.msg import PoseWithCovarianceStamped
from ros_gz_interfaces.msg import Contacts
from rcl_interfaces.srv import SetParameters,GetParameters,SetParametersAtomically
from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene
from controller_manager_msgs.srv import ListControllers
from lifecycle_msgs.srv import GetState,ChangeState
from lifecycle_msgs.msg import State, Transition
from ament_index_python.packages import get_package_share_directory
from rosidl_runtime_py.convert import message_to_ordereddict
from .mission_journal import MissionJournal
from .joint_state_window import JointStateWindow,fixture_spec,validate_fixture_window
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer,TransformListener
from tf2_geometry_msgs import do_transform_pose
from rclpy.time import Time
from pick_place_orchestrator.action import PickPlaceMission
from .kitchen_registry import OBJECTS
from .payload_envelope import footprint_bounds

class ContinuousMission(Node):
 def __init__(self):
  super().__init__('continuous_mission')
  for k,v in [('targets',''),('evidence_dir',''),('mission_items',3),('documented_initial_prior_map',[-4.,0.,0.]),('focused_test',False),('focused_initial_pose_map',[4.5,2.5,1.5707963267948966]),('focus_target','salt_jar'),('single_target',''),('readiness_only',False),('transit_probe',False),('transport_profile_file',''),('transport_probe',''),('return_navigation_probe',False),('return_checkpoint_yaw',0.0)]:self.declare_parameter(k,v)
  self.segmentation_enabled=self.declare_parameter('segmentation_enabled',False).value
  self.config=yaml.safe_load(Path(self.get_parameter('targets').value).read_text());self.folder=Path(self.get_parameter('evidence_dir').value);self.folder.mkdir(parents=True,exist_ok=True)
  self.mission_id='continuous_'+uuid.uuid4().hex;self.active=None;self.active_handle=None;self.route_checkpoint=None;self.owned_backup_handle=None;self.feedback_token=None;self.first_useful_feedback=None;self.latest_feedback_step=None;self.busy=False;self.finished=False;self.anchor={};self.pending_scene=None;self.scene_lock=threading.RLock();self.odom=None;self.amcl=None;self.joints={}
  self.fixture=fixture_spec(Path(get_package_share_directory('mobile_manipulator_gazebo'))/'config/gazebo_controllers.yaml',Path(get_package_share_directory('mobile_manipulator_moveit_config'))/'config/mobile_manipulator.srdf');self.joint_window=JointStateWindow(self.fixture);self.initial_snapshot_saved=False;self.state_fault=None;self.stop_requested=False;self.initial_inputs=(self.folder/'initial_joint_inputs.jsonl').open('a',buffering=1)
  self.controller_list=self.create_client(ListControllers,'/controller_manager/list_controllers');self.nomotion=self.create_client(Empty,'/request_nomotion_update');self.map_clients={name:(self.create_client(GetState,'/'+name+'/get_state'),self.create_client(ChangeState,'/'+name+'/change_state')) for name in ['localization_map_server','amcl','map_server']};self.startup_ready=threading.Event();self.startup_error=None
  self.navigation_states = {
   name: self.create_client(GetState, f'/{name}/get_state')
   for name in ('controller_server', 'planner_server', 'behavior_server', 'bt_navigator')
  }
  self.states={c:{'instance_id':c+'_one','state':'AT_PICKUP'} for c in ['salt_jar','mustard_bottle','tea_box']}
  self.events=MissionJournal(self.folder/'continuous_events.jsonl')
  self.tf=Buffer();self.listener=TransformListener(self.tf,self)
  self.action=ActionClient(self,PickPlaceMission,'/pick_place_mission');self.backup=ActionClient(self,BackUp,'/backup');self.costmap=self.create_client(GetCostmap,'/global_costmap/get_costmap');self.getscene=self.create_client(GetPlanningScene,'/get_planning_scene');self.optimizer_scene=self.create_client(GetPlanningScene,'/continuous/optimizer_scene_audit');self.apply=self.create_client(ApplyPlanningScene,'/apply_planning_scene')
  self.params={name:self.create_client(SetParameters,'/'+name+'/set_parameters') for name in ['pick_place_orchestrator_node','stage3_laser_docking']}
  self.state_pub=self.create_publisher(String,'/continuous/object_states',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));self.status_pub=self.create_publisher(String,'/continuous/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));self.contacts=self.create_publisher(Contacts,'/stage3/contacts',10);self.event_pub=self.create_publisher(String,'/continuous/events',20)
  self.mission_worker=None
  self.map_worker=None
  self.subs=[self.create_subscription(Contacts,'/continuous/contacts/'+c,lambda m,c=c:self.contacts.publish(m) if c==self.active else None,10) for c in self.states]
  self.create_subscription(Odometry,'/odom',lambda m:self.receive('odom',m),qos_profile_sensor_data);self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:self.receive('amcl',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.profile_lock=threading.RLock();self.profile_group=ReentrantCallbackGroup();self.profile_active=False;self.profile_original={}
  path=self.get_parameter('transport_profile_file').value;self.profile_config=yaml.safe_load(Path(path).read_text()) if path else None
  self.docking_stop=self.create_client(Trigger,'/stage3/stop_docking',callback_group=self.profile_group)
  self.profile_get={n:self.create_client(GetParameters,'/'+n+'/get_parameters',callback_group=self.profile_group) for n in ['controller_server','velocity_smoother']}
  self.profile_set={n:self.create_client(SetParametersAtomically,'/'+n+'/set_parameters_atomically',callback_group=self.profile_group) for n in self.profile_get}
  self.create_service(Trigger,'/continuous/prepare_loaded_navigation',self.loaded_navigation_profile,callback_group=self.profile_group)
  self.create_subscription(JointState,'/joint_states',self.receive_joints,qos_profile_sensor_data)
  self.create_service(Trigger,'/continuous/stop',self.safe_stop);self.create_service(Trigger,'/continuous/start',self.start);self.create_timer(.2,self.refresh_scene);self.publish_states();self.event('ready',initial_pose=(self.get_parameter('focused_initial_pose_map').value if self.get_parameter('focused_test').value else self.get_parameter('documented_initial_prior_map').value),truth_used=False);self.map_worker=threading.Thread(target=self.initialize_map_lifecycles);self.map_worker.start()
 def receive_joints(self,msg,info):
  stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;receipt=self.now();wall=time.monotonic();unix=time.time();source='/joint_states|frame:'+msg.header.frame_id
  with self.joint_window.lock:
   if not self.initial_snapshot_saved and set(msg.name)&self.joint_window.required:
    finite=lambda values:[float(v) if math.isfinite(v) else None for v in values]
    row={'source_sim':stamp,'receipt_sim':receipt,'receipt_monotonic':wall,'receipt_unix':unix,'source':source,'dds_source_timestamp_ns':int(info['source_timestamp']),'dds_received_timestamp_ns':int(info['received_timestamp']),'publication_sequence_number':info.get('publication_sequence_number'),'source_identity_note':'Installed rclpy MessageInfo does not expose publisher GID; source is logical topic/frame, endpoint graph recorded separately, no per-message endpoint attribution','names':list(msg.name),'positions':finite(msg.position),'velocities':finite(msg.velocity),'efforts':finite(msg.effort)}
    self.initial_inputs.write(json.dumps(row)+'\n')
   self.joint_window.ingest(list(msg.name),list(msg.position),stamp,receipt,wall,unix,list(msg.velocity),list(msg.effort),source,int(info['source_timestamp']))
   for name,value in self.joint_window.values.items():self.joints[name]=(value['position'],value['source_sim'])
   if self.joint_window.clock_fault:self.state_fault='ROS simulation clock reset / epoch mismatch'
 def receive(self,key,msg):
  setattr(self,key,msg);setattr(self,key+'_wall',time.monotonic())
 def now(self):return self.get_clock().now().nanoseconds*1e-9
 def event(self,kind,**data):
  row={'mission_id':self.mission_id,'event':kind,'wall_unix':time.time(),'monotonic':time.monotonic(),'sim':self.now(),'active_class':self.active,**data};encoded=self.events.append(row);self.event_pub.publish(String(data=encoded))
 def publish_states(self):self.state_pub.publish(String(data=json.dumps({'mission_id':self.mission_id,'sim':self.now(),'objects':self.states})))
 def status(self,state,**extra):self.status_pub.publish(String(data=json.dumps({'mission_id':self.mission_id,'status':state,'sim':self.now(),**extra})))
 def wait(self,f,seconds=20,allow_stop=True):
  end=time.monotonic()+seconds
  while rclpy.ok() and not f.done() and time.monotonic()<end:
   if allow_stop and (self.stop_requested or self.state_fault):raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
   time.sleep(.02)
  if not f.done():raise RuntimeError('future deadline')
  result=f.result()
  if result is None:raise RuntimeError('empty service/action result')
  return result
 def service(self,c,q,seconds=20):
  if not c.wait_for_service(timeout_sec=seconds):raise RuntimeError('unavailable '+c.srv_name)
  return self.wait(c.call_async(q),seconds)
 def configure(self,name,values):
  q=SetParameters.Request();q.parameters=[Parameter(k,value=v).to_parameter_msg() for k,v in values.items()];r=self.service(self.params[name],q)
  if not all(x.successful for x in r.results):raise RuntimeError('parameter rejection '+str(r.results))
  self.event('parameters_acknowledged',node=name,parameters=values)
 def base(self):
  t=self.tf.lookup_transform('map','base_footprint',Time());p=t.transform.translation;q=t.transform.rotation
  return [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
 def start(self,req,res):
  if self.busy or self.finished:res.success=False;res.message='Already running or finished; no implicit reset';return res
  self.busy=True;self.event('external_request');self.mission_worker=threading.Thread(target=self.run);self.mission_worker.start();res.success=True;res.message=self.mission_id;return res
 def safe_stop(self,req,res):
  if self.finished:res.success=True;res.message='already finished; no reset or resume';return res
  self.stop_requested=True;self.event('user_safe_stop_requested',policy='cancel only owned action handles; preserve incomplete state; no reset/resume')
  docking_ready=self.docking_stop.service_is_ready()
  if docking_ready:
   future=self.docking_stop.call_async(Trigger.Request());future.add_done_callback(lambda f:self.event('owned_docking_stop_ack',success=bool(f.result() and f.result().success),message=f.result().message if f.result() else 'empty response'))
  else:self.event('owned_docking_stop_unavailable')
  for role,handle in [('subtask',self.active_handle),('empty_backup',self.owned_backup_handle),('route_checkpoint',getattr(self.route_checkpoint,'handle',None))]:
   if handle is not None:
    cancel=handle.cancel_goal_async();cancel.add_done_callback(lambda f,role=role:self.event('owned_action_cancel_ack',role=role,return_code=int(f.result().return_code),goals_canceling=len(f.result().goals_canceling)) if f.result() else self.event('owned_action_cancel_error',role=role))
    result=handle.get_result_async();result.add_done_callback(lambda f,role=role:self.event('owned_action_terminal_after_stop',role=role,status=int(f.result().status)) if f.result() else self.event('owned_action_terminal_error',role=role))
  res.success=docking_ready;res.message='owned actions cancellation and docking latch requested; mission incomplete' if docking_ready else 'actions canceled but docking stop unavailable; bounded cleanup required';return res
 def sleep_sim(self,seconds):
  initial=self.now();deadline=time.monotonic()+seconds*4+30
  while self.now()-initial<seconds:
   if self.stop_requested or self.state_fault:raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
   if not rclpy.ok() or time.monotonic()>deadline:raise RuntimeError('simulation clock/stability wait deadline')
   time.sleep(.05)
 def read_scene(self, client, components, stage, timeout=2):
  if not hasattr(self, 'scene_request_ids'):
   self.scene_request_ids=itertools.count(1)
  request_id=next(self.scene_request_ids)
  action=[int(v) for v in self.active_handle.goal_id.uuid] if self.active_handle else None
  context=dict(request_id=request_id,scene_service=client.srv_name,components=components,
               stage=stage,action_uuid=action,consumer_thread=threading.get_native_id())
  if not client.wait_for_service(timeout_sec=timeout):
   self.event('scene_read_observation',outcome='service_unavailable',**context)
   raise RuntimeError('Planning scene service unavailable: '+client.srv_name)
  request=GetPlanningScene.Request()
  request.components.components=components
  sent=time.monotonic()
  sent_sim=self.now()
  future=client.call_async(request)
  completed=[]
  future.add_done_callback(lambda _:completed.append((time.monotonic(),threading.get_native_id())))
  try:
   snapshot=self.wait(future,timeout).scene
  except Exception as error:
   client.remove_pending_request(future)
   self.event('scene_read_observation',outcome='response_timeout' if str(error)=='future deadline' else 'read_interrupted',
              send_monotonic_s=sent,send_sim_s=sent_sim,elapsed_s=time.monotonic()-sent,error=str(error),**context)
   raise
  received=time.monotonic()
  world_ids=[obj.id for obj in snapshot.world.collision_objects]
  attached_ids=[body.object.id for body in snapshot.robot_state.attached_collision_objects]
  self.event('scene_read_observation',outcome='response',send_monotonic_s=sent,send_sim_s=sent_sim,
             consumer_received_monotonic_s=received,elapsed_s=received-sent,
             callback_monotonic_s=completed[0][0] if completed else None,
             callback_thread=completed[0][1] if completed else None,
             response_size_bytes=len(serialize_message(snapshot)),scene_name=snapshot.name,
             world_geometry_sha256=hashlib.sha256(serialize_message(snapshot.world)).hexdigest(),
             world_ids=world_ids,attached_ids=attached_ids,**context)
  return snapshot
 def scene(self):
  return self.read_scene(self.getscene,2|4|16|128,'central_verify')
 def anchor_placed(self,cls):
  scene=self.scene();oid='payload_'+cls
  attached=[o.object.id for o in scene.robot_state.attached_collision_objects];found=[o for o in scene.world.collision_objects if o.id==oid]
  if attached or len(found)!=1:raise RuntimeError('detach scene ownership invalid '+oid)
  obj=copy.deepcopy(found[0]);tf=self.tf.lookup_transform('map',obj.header.frame_id,Time());obj.pose=do_transform_pose(obj.pose,tf);obj.header.frame_id='map'
  # Preserve exact geometry and add separate conservative occupancy envelope only
  # when independently justified; never shrink or replace the physical payload.
  with self.scene_lock:self.anchor[cls]=obj
  self.event('placed_model_anchored',occupancy_padding_xyz_m=[.05,.05,.02],object_id=oid,map_pose={'position':[obj.pose.position.x,obj.pose.position.y,obj.pose.position.z],'orientation':[obj.pose.orientation.x,obj.pose.orientation.y,obj.pose.orientation.z,obj.pose.orientation.w]},source='FK/grasp-model plus measured TF; not independent observed settled pose',uncertainty='unmeasured post-release settling; controlled-envelope evaluation required',world_ids=[o.id for o in scene.world.collision_objects],attached_ids=attached)
  self.states[cls]['state']='PLACED';self.publish_states()
  self.refresh_scene()
  time.sleep(.4)
  verify=self.scene();ids={o.id for o in verify.world.collision_objects}
  if any('payload_'+c not in ids for c in self.anchor):raise RuntimeError('placed object missing in readback')
  deadline=time.monotonic()+5
  expected={'payload_'+c for c in self.anchor}
  missing=sorted(expected)
  attached_ids=[]
  optimizer_ids=set()
  while time.monotonic()<deadline:
   other=self.read_scene(self.optimizer_scene,1023,'placed_optimizer_ack',min(2,deadline-time.monotonic()))
   optimizer_ids={obj.id for obj in other.world.collision_objects}
   missing=sorted(expected-optimizer_ids)
   attached_ids=sorted(body.object.id for body in other.robot_state.attached_collision_objects)
   if not missing and not attached_ids:
    break
   self.event('optimizer_scene_mismatch',missing_world_ids=missing,unexpected_attached_ids=attached_ids)
   time.sleep(.1)
  if missing or attached_ids:
   raise RuntimeError(f'Optimizer scene readback failed: missing_world_ids={missing}, unexpected_attached_ids={attached_ids}')
  self.event('optimizer_scene_readback',world_ids=sorted(optimizer_ids),attached_ids=attached_ids,source='read-only own PlanningSceneMonitor, subscribed to central monitored scene')
  self.event('scene_persistence_readback',placed_ids=['payload_'+c for c in self.anchor],attached_ids=[o.object.id for o in verify.robot_state.attached_collision_objects])
 def refresh_scene(self):
  with self.scene_lock:
   if self.pending_scene:
    if not self.pending_scene.done():return
    try:
     if not self.pending_scene.result().success:raise RuntimeError('scene apply rejected')
    except Exception as e:self.event('scene_update_error',error=str(e))
    self.pending_scene=None
   if not self.anchor or not self.apply.service_is_ready():return
   try:tf=self.tf.lookup_transform('base_footprint','map',Time())
   except Exception:return
   q=ApplyPlanningScene.Request();q.scene.is_diff=True;q.scene.robot_state.is_diff=True
   for stored in self.anchor.values():
    obj=copy.deepcopy(stored);obj.pose=do_transform_pose(obj.pose,tf);obj.header.frame_id='base_footprint';obj.operation=obj.ADD;q.scene.world.collision_objects.append(obj)
    envelope=copy.deepcopy(obj);envelope.id='placed_uncertainty_'+stored.id
    for primitive in envelope.primitives:
     if primitive.type==SolidPrimitive.BOX:primitive.dimensions=[primitive.dimensions[0]+.10,primitive.dimensions[1]+.10,primitive.dimensions[2]+.04]
     elif primitive.type==SolidPrimitive.CYLINDER:primitive.dimensions=[primitive.dimensions[0]+.04,primitive.dimensions[1]+.05]
    q.scene.world.collision_objects.append(envelope)
   self.pending_scene=self.apply.call_async(q)
 def wait_stopped(self):
  deadline=time.monotonic()+4;since=None
  while time.monotonic()<deadline:
   msg=self.odom;now=self.now();fresh=msg is not None and -.02<=now-(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)<=.5
   still=fresh and math.hypot(msg.twist.twist.linear.x,msg.twist.twist.linear.y)<=self.profile_config['stationary_linear_m_s'] and abs(msg.twist.twist.angular.z)<=self.profile_config['stationary_angular_rad_s']
   if still:
    if since is None:since=now
    if now-since>=self.profile_config['stationary_hold_sim_s']:return message_to_ordereddict(msg)
   else:since=None
   time.sleep(.03)
  raise RuntimeError('loaded profile transition requires actual stopped base')
 def profile_values(self,node,names):
  c=self.profile_get[node]
  if not c.wait_for_service(timeout_sec=3):raise RuntimeError('missing parameter readback '+node)
  q=GetParameters.Request();q.names=list(names);reply=self.wait(c.call_async(q),3,False);values={}
  for name,value in zip(names,reply.values):
   if value.type==3:values[name]=value.double_value
   elif value.type==8:values[name]=list(value.double_array_value)
   else:raise RuntimeError('unexpected controller parameter type '+node+'/'+name)
  return values
 def set_profile_values(self,node,values):
  c=self.profile_set[node]
  if not c.wait_for_service(timeout_sec=3):raise RuntimeError('missing atomic parameter service '+node)
  q=SetParametersAtomically.Request();q.parameters=[Parameter(k,value=v).to_parameter_msg() for k,v in values.items()];reply=self.wait(c.call_async(q),3,False)
  if not reply.result.successful:raise RuntimeError('profile rejected '+node+': '+reply.result.reason)
  actual=self.profile_values(node,values)
  if actual!=values:raise RuntimeError('profile readback mismatch '+node)
  return actual
 def loaded_navigation_profile(self,req,res):
  try:
   with self.profile_lock:
    if not self.profile_config or self.active!='mustard_bottle' or self.states[self.active]['state']!='HELD':raise RuntimeError('loaded mustard profile requested outside its qualified phase')
    if self.profile_active:res.success=True;res.message='already verified active';return res
    odom=self.wait_stopped();scene=self.scene();attached=scene.robot_state.attached_collision_objects
    if len(attached)!=1 or attached[0].object.id!='payload_mustard_bottle':raise RuntimeError('mustard-only attached scene required')
    window=self.joint_window.snapshot(self.now(),False)
    if not window['ready']:raise RuntimeError('fresh coherent state required before loaded profile')
    obj=attached[0].object;tf=self.tf.lookup_transform('base_footprint',obj.header.frame_id,Time());tf_age=self.now()-(tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9)
    if not -.02<=tf_age<=.5:raise RuntimeError('fresh FK required for positive-padded carrying footprint')
    base_pose=do_transform_pose(obj.pose,tf);envelope=footprint_bounds(message_to_ordereddict(base_pose),[message_to_ordereddict(p) for p in obj.primitives],[message_to_ordereddict(p) for p in obj.primitive_poses])
    if not envelope['inside_existing_footprint']:raise RuntimeError('positive-padded carried payload exceeds existing Nav2 footprint')
    self.profile_original={node:self.profile_values(node,cfg['loaded']) for node,cfg in self.profile_config['nodes'].items()}
    for node,cfg in self.profile_config['nodes'].items():
     if self.profile_original[node]!=cfg['baseline']:raise RuntimeError('unloaded controller baseline mismatch '+node)
    applied=[]
    try:
     for node,cfg in self.profile_config['nodes'].items():self.set_profile_values(node,cfg['loaded']);applied.append(node)
     if self.stop_requested or self.state_fault:raise RuntimeError('stop during safe stationary profile transaction')
    except Exception:
     for node in reversed(applied):self.set_profile_values(node,self.profile_original[node])
     raise
    actual_parameters={node:self.profile_values(node,cfg['loaded']) for node,cfg in self.profile_config['nodes'].items()}
    # Reacquire state AFTER the parameter RPCs; an early cached snapshot cannot
    # establish current carrying geometry at the acknowledgement boundary.
    odom=self.wait_stopped();scene=self.scene();attached=scene.robot_state.attached_collision_objects
    if len(attached)!=1 or attached[0].object.id!='payload_mustard_bottle':raise RuntimeError('attached ownership changed during stopped profile transaction')
    window=self.joint_window.snapshot(self.now(),False)
    if not window['ready']:raise RuntimeError('state became stale during stopped profile transaction')
    obj=attached[0].object;tf=self.tf.lookup_transform('base_footprint',obj.header.frame_id,Time());tf_age=self.now()-(tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9)
    if not -.02<=tf_age<=.5:raise RuntimeError('stale FK at loaded profile acknowledgement')
    envelope=footprint_bounds(message_to_ordereddict(do_transform_pose(obj.pose,tf)),[message_to_ordereddict(p) for p in obj.primitives],[message_to_ordereddict(p) for p in obj.primitive_poses])
    if not envelope['inside_existing_footprint']:raise RuntimeError('current positive envelope exceeds Nav2 footprint')
    self.profile_active=True
    snapshot={'mission_id':self.mission_id,'class':self.active,'sim':self.now(),'wall_unix':time.time(),'source':'actual runtime planning scene and stopped odometry; no Gazebo truth','odom':odom,'joint_window':window,'attached_object':message_to_ordereddict(attached[0]),'carried_footprint':envelope,'footprint_tf':message_to_ordereddict(tf),'profile':self.profile_config,'original_parameters':self.profile_original,'actual_parameters':actual_parameters}
    path=self.folder/'mustard_loaded_navigation_model.json';temp=path.with_suffix('.tmp');temp.write_text(json.dumps(snapshot,indent=2));temp.replace(path)
    self.event('loaded_profile_applied',profile=self.profile_config['version'],parameters=snapshot['actual_parameters'],base_pose=self.base(),model_snapshot=str(path),model_snapshot_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),stationary_confirmed=True)
    res.success=True;res.message='loaded profile atomically acknowledged per node and read back while stopped'
  except Exception as e:
   rollback={}
   for node in reversed(locals().get('applied',[])):
    try:rollback[node]={'restored':self.set_profile_values(node,self.profile_original[node])}
    except Exception as failure:rollback[node]={'restore_error':str(failure)}
   self.profile_active=any('restore_error' in v for v in rollback.values())
   res.success=False;res.message=str(e);self.event('loaded_profile_rejected',reason=str(e),rollback=rollback,no_navigation_goal_allowed=True)
  return res
 def restore_loaded_profile(self):
  with self.profile_lock:
   if not self.profile_active:return
   odom=self.wait_stopped();scene=self.scene()
   if scene.robot_state.attached_collision_objects:raise RuntimeError('refusing unloaded restore with attachment')
   for name,expected in zip(self.fixture['arm'],[self.fixture['expected'][n] for n in self.fixture['arm']]):
    value,stamp=self.joints.get(name,(float('nan'),-1))
    if not math.isfinite(value) or not -.02<=self.now()-stamp<=.5 or abs(value-expected)>=.01:raise RuntimeError('profile restore requires fresh actual stow')
   before={node:self.profile_values(node,cfg['loaded']) for node,cfg in self.profile_config['nodes'].items()}
   if any(before[node]!=cfg['loaded'] for node,cfg in self.profile_config['nodes'].items()):raise RuntimeError('loaded parameters changed unexpectedly')
   restored={node:self.set_profile_values(node,self.profile_original[node]) for node in self.profile_original};self.profile_active=False;self.event('loaded_profile_restored',parameters=restored,base_pose=self.base(),stationary_confirmed=True,empty_scene=True,stowed=True)
 def activate_static_navigation_map(self,name):
  # Sole lifecycle owner in the optional final launch. Inspect actual state
  # after a lost service response; do not repeat a completed transition/reset.
  for attempt in range(8):
   if self.stop_requested:raise RuntimeError('USER_STOP_REQUESTED')
   try:
    state=self.service(self.map_clients[name][0],GetState.Request(),3).current_state
    self.event('static_map_lifecycle_state',node=name,state=state.id,label=state.label,attempt=attempt)
    if state.id==3:return
    transition=Transition.TRANSITION_CONFIGURE if state.id==1 else (Transition.TRANSITION_ACTIVATE if state.id==2 else None)
    if transition is None:raise RuntimeError('unexpected static map lifecycle state '+str(state.id))
    q=ChangeState.Request();q.transition.id=transition;self.service(self.map_clients[name][1],q,3)
   except RuntimeError as e:self.event('static_map_lifecycle_retry',node=name,reason=str(e),policy='next GetState determines whether a transition completed; no reset/cleanup')
   time.sleep(.15)
  raise RuntimeError('bounded lifecycle initialization failed '+name)
 def initialize_map_lifecycles(self):
  # Same startup transitions as Nav2 autostart, one explicit owner each.
  # Start before delayed navigation activation so AMCL TF is available; a lost
  # configure acknowledgement is resolved using actual GetState, never reset.
  try:
   end=time.monotonic()+90
   while self.now()<1 or self.odom is None:
    if self.stop_requested or time.monotonic()>end:raise RuntimeError('startup clock/odometry unavailable or stopped')
    time.sleep(.1)
   for name in ['localization_map_server','amcl','map_server']:self.activate_static_navigation_map(name)
   self.event('startup_lifecycles_ready',nodes=['localization_map_server','amcl','map_server'],no_motion=True)
  except Exception as error:self.startup_error=str(error);self.event('startup_lifecycles_failed',reason=self.startup_error)
  finally:self.startup_ready.set()
 def wait_for_navigation_activation(self):
  # An advertised action server can still reject goals while Nav2 is inactive.
  deadline = time.monotonic() + 60.
  states = {}
  while time.monotonic() < deadline:
   if self.stop_requested or self.state_fault:
    raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
   for name, client in self.navigation_states.items():
    if not client.service_is_ready():
     states[name] = None
     continue
    remaining = deadline - time.monotonic()
    if remaining <= 0:
     break
    states[name] = self.wait(client.call_async(GetState.Request()), min(remaining, 3.)).current_state.id
   if all(states.get(name) == State.PRIMARY_STATE_ACTIVE for name in self.navigation_states):
    self.event('navigation_lifecycles_active', states=states, no_motion=True)
    return
   time.sleep(.2)
  raise RuntimeError(f'Nav2 activation deadline: {states}')
 def initial_readiness(self):
  # Calls are on the mission worker, never inside a subscription callback.
  import hashlib
  deadline=time.monotonic()+45;last_update=0.;last_reason=None
  while time.monotonic()<deadline:
   if self.stop_requested or self.state_fault:raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
   reasons=[];now=self.now()
   if now-last_update>1. or last_update==0:
    self.service(self.nomotion,Empty.Request(),5);last_update=now
   controllers=self.service(self.controller_list,ListControllers.Request(),5)
   active={c.name:c.state for c in controllers.controller}
   if not all(active.get(c)=='active' for c in self.fixture['required_controllers']):reasons.append('required controller not active')
   scene=self.scene();world_ids=[o.id for o in scene.world.collision_objects];attached=[o.object.id for o in scene.robot_state.attached_collision_objects]
   if attached or any(x.startswith('payload_') or x=='target_payload' for x in world_ids):reasons.append('initial scene has existing payload/attachment')
   transforms={}
   for parent,child in [('map','base_footprint'),('base_footprint','ur5e_tool0')]:
    try:
     tf=self.tf.lookup_transform(parent,child,Time());age=self.now()-(tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9)
     if not -.02<=age<=.5:reasons.append('stale TF '+parent+'<-'+child)
     transforms[parent+'<-'+child]={'transform':message_to_ordereddict(tf),'age_sim_s':age}
    except Exception as e:reasons.append('TF unavailable '+str(e))
   amcl=self.amcl;age=self.now()-(amcl.header.stamp.sec+amcl.header.stamp.nanosec*1e-9) if amcl else float('inf')
   if not -.02<=age<=.5:reasons.append('fresh AMCL laser measurement pending')
   with self.joint_window.lock:
    captured=self.now();mono=time.monotonic();window=self.joint_window.snapshot(captured);validation=validate_fixture_window(window,self.fixture)
    if not validation['passed']:reasons.extend(validation['failures'])
    actual=dict(zip(scene.robot_state.joint_state.name,scene.robot_state.joint_state.position))
    for name,item in window['joints'].items():
     tolerance=self.fixture['arm_tolerance'] if name in self.fixture['arm'] else self.fixture['finger_tolerance']
     if name not in actual or abs(actual[name]-item['position'])>=tolerance:reasons.append('planning-scene measured state disagreement '+name)
    if not reasons:
     publishers=[{'node':v.node_name,'namespace':v.node_namespace,'gid':bytes(v.endpoint_gid).hex(),'type':v.topic_type,'reliability':str(v.qos_profile.reliability),'durability':str(v.qos_profile.durability)} for v in self.get_publishers_info_by_topic('/joint_states')]
     if sum(v['node']=='joint_state_broadcaster' for v in publishers)!=1:raise RuntimeError('Missing/ambiguous required joint-state controller publisher authority')
     snapshot={'schema':'continuous-online-readiness-v1','passed':True,'mission_id':self.mission_id,'captured_sim':captured,'captured_monotonic':mono,'captured_unix':time.time(),'joint_window':window,'joint_validation':validation,'controllers':active,'controller_service':'/controller_manager/list_controllers','tf':transforms,'amcl':message_to_ordereddict(amcl),'amcl_age_sim_s':age,'localization_refresh':'AMCL request_nomotion_update uses actual laser measurement; NOT pose reset','world_ids':world_ids,'attached_ids':attached,'planning_scene_joint_state':message_to_ordereddict(scene.robot_state.joint_state),'publishers':publishers,'publisher_identity_scope':'Endpoint GIDs are graph evidence, not per-message GIDs; installed rclpy supplies timestamps/sequences only. Required-state authority is the active joint_state_broadcaster; disjoint wheel updates never erase arm state.','configuration':self.fixture,'empty_gripper_semantics':'actual closed initial fingers plus no attached payload; independent initial object support evidence required'}
     self.initial_inputs.flush();os.fsync(self.initial_inputs.fileno());encoded=json.dumps(snapshot,indent=2);temp=self.folder/'initial_readiness.tmp';temp.write_text(encoded);temp.replace(self.folder/'initial_readiness.json');self.initial_snapshot_saved=True;digest=hashlib.sha256(encoded.encode()).hexdigest()
     self.event('readiness_accepted',snapshot_sha256=digest,captured_sim=captured,required_joints=window['required_joints'],truth_used=False)
     return {**snapshot,'snapshot_sha256':digest}
   reason='; '.join(sorted(set(reasons)))
   if reason!=last_reason:self.event('readiness_wait',reason=reason);self.status('READINESS',reason=reason);last_reason=reason
   time.sleep(.1)
  raise RuntimeError('initial readiness deadline: '+str(last_reason))
 def run(self):
  try:
   if not self.action.wait_for_server(timeout_sec=90):raise RuntimeError('orchestrator unavailable')
   if not self.startup_ready.wait(90):raise RuntimeError('startup lifecycle readiness deadline')
   if self.startup_error:raise RuntimeError(self.startup_error)
   end=time.monotonic()+90
   while self.now()<1 or self.odom is None or self.amcl is None:
    if time.monotonic()>end:
     self.event('initial_sensor_deadline',clock_sim_s=self.now(),odometry_available=self.odom is not None,
                amcl_available=self.amcl is not None,no_motion=True)
     raise RuntimeError('initial sensor/localization unavailable')
    time.sleep(.1)
   # A live AMCL pose alone does not prove the global static map arrived.
   ready_end=time.monotonic()+60
   while True:
    if self.costmap.service_is_ready():
     cost=self.wait(self.costmap.call_async(GetCostmap.Request()),5).map
     if cost.metadata.size_x==320 and cost.metadata.size_y==240 and abs(cost.metadata.resolution-.05)<1e-6 and abs(cost.metadata.origin.position.x+8)<1e-6 and abs(cost.metadata.origin.position.y+6)<1e-6:
      self.event('navigation_map_ready',size=[cost.metadata.size_x,cost.metadata.size_y],resolution=cost.metadata.resolution,origin=[cost.metadata.origin.position.x,cost.metadata.origin.position.y]);break
    if time.monotonic()>ready_end:raise RuntimeError('Static global costmap not initialized; no navigation commanded')
    time.sleep(.5)
   self.wait_for_navigation_activation()
   initial=self.base();expected=self.get_parameter('focused_initial_pose_map').value if self.get_parameter('focused_test').value else self.get_parameter('documented_initial_prior_map').value
   if math.hypot(initial[0]-expected[0],initial[1]-expected[1])>.25 or abs(math.remainder(initial[2]-expected[2],2*math.pi))>.15:raise RuntimeError('not at documented initial pose')
   snapshot=self.initial_readiness()
   self.event('initial_state',base_pose=initial,scene_ids=snapshot['world_ids'],readiness_snapshot_sha256=snapshot['snapshot_sha256'],readiness_source='prospective joint-name-aware online gate');self.status('RUNNING')
   if self.get_parameter('readiness_only').value:
    self.finished=True;self.event('readiness_probe_complete',no_motion=True);self.status('READINESS_COMPLETE',no_motion=True);return
   if self.get_parameter('return_navigation_probe').value:
    if not self.get_parameter('focused_test').value:raise RuntimeError('Return navigation probe must be focused')
    self.return_observation_checkpoint(1);self.sleep_sim(2);self.finished=True;self.event('focused_return_navigation_complete',full_acceptance_eligible=False);self.status('FOCUSED_COMPLETE');return
   # Initial known-map route is executed ONCE; each following BT starts at the
   # actual previous delivery pose. No home goals, reset calls or entity APIs.
   if self.get_parameter('focused_test').value:self.event('focused_fixture_skip_initial_route',full_acceptance_eligible=False)
   else:self.initial_route()
   if self.get_parameter('transit_probe').value:
    self.sleep_sim(2);self.finished=True;self.event('focused_transit_probe_complete',base_pose=self.base());self.status('FOCUSED_COMPLETE');return
   targets=self.config['mission_order'][:self.get_parameter('mission_items').value]
   if self.get_parameter('single_target').value:
    if self.get_parameter('mission_items').value!=1:raise RuntimeError('Single-target development mode requires exactly one item')
    targets=[k for k,v in self.config['targets'].items() if v['object_class']==self.get_parameter('single_target').value]
   if self.get_parameter('focused_test').value:targets=[k for k,v in self.config['targets'].items() if v['object_class']==self.get_parameter('focus_target').value]
   for index,name in enumerate(targets):
    target=self.config['targets'][name];cls=target['object_class'];spec=OBJECTS[cls];self.active=cls
    if self.scene().robot_state.attached_collision_objects:raise RuntimeError('Cannot start next item with an attached payload')
    self.states[cls]['state']='SELECTED';self.publish_states();start=self.base();self.event('subtask_start',subtask=index+1,target_id=name,base_pose=start,objects=self.states)
    self.configure('pick_place_orchestrator_node',{'continuous_pickup_dock_pose':[float(v) for v in self.config['pickup_dock_pose_map']],'kitchen_target_class':cls,'kitchen_initial_detector':'yolo11_seg' if self.segmentation_enabled else ('yolo11' if cls=='salt_jar' else 'baseline'),'kitchen_close_detector':'yolo11_seg' if self.segmentation_enabled else 'baseline','kitchen_payload_shape':spec.get('shape','cylinder'),'kitchen_payload_width':float(spec.get('width',.05)),'kitchen_payload_depth':float(spec.get('depth',.04)),'kitchen_payload_height':float(spec['height']),'kitchen_payload_radius':float(spec['radius']),'kitchen_collision_parts_json':json.dumps(spec['parts']),'kitchen_grasp_height':.04 if cls=='tea_box' else .025,'kitchen_closing_position':float(spec['closing_position']),'kitchen_supported_center':float(target['support_height_m']+spec['height']/2),'continuous_wrist_flip_sign':int(target.get('wrist_flip_sign',1)),'continuous_preplacement_clearance':float(target.get('preplacement_bottom_clearance_m',.02)),'continuous_counter_withdrawal':float(target.get('withdrawal_m',.18)),'continuous_place_planner':target.get('transfer_planner','PTP'),'continuous_support_id':target['support_id'],'continuous_dock_pose':[float(v) for v in target['docking_candidates_xyz_yaw'][0]]})
    dock=target['docking_candidates_xyz_yaw'][0]
    self.configure('stage3_laser_docking',{'payload_contact_name':cls,'pickup_dock_pose':[0.,0.,0.],'delivery_dock_pose':[float(v) for v in dock],'continuous_mode':name!='existing_red_container','continuous_visual_reference':name!='existing_red_container'})
    if index>0:self.return_observation_checkpoint(index)
    goal=PickPlaceMission.Goal();goal.pick_pose.header.frame_id='map';goal.pick_pose.header.stamp=self.get_clock().now().to_msg();goal.pick_pose.pose.position.x=4.5;goal.pick_pose.pose.position.y=4.;goal.pick_pose.pose.position.z=.8;goal.pick_pose.pose.orientation.w=1.
    p=target['object_origin_pose_xyz_rpy'];goal.place_pose.header.frame_id='map';goal.place_pose.header.stamp=self.get_clock().now().to_msg();goal.place_pose.pose.position.x,goal.place_pose.pose.position.y,goal.place_pose.pose.position.z=map(float,p[:3]);goal.place_pose.pose.orientation.z=math.sin(p[5]/2);goal.place_pose.pose.orientation.w=math.cos(p[5]/2)
    token=self.mission_id+'/'+str(index+1);self.feedback_token=token;self.active_handle=None;self.first_useful_feedback=None;self.latest_feedback_step=None
    handle=self.wait(self.action.send_goal_async(goal,feedback_callback=lambda msg,t=token:self.feedback(msg,t)),15)
    if not handle.accepted:raise RuntimeError('subtask action rejected')
    self.active_handle=handle;self.event('action_accepted',goal_id=[int(v) for v in handle.goal_id.uuid]);reply=self.wait_for_subtask_result(handle);self.feedback_token=None;self.active_handle=None;self.event('action_result',goal_id=[int(v) for v in handle.goal_id.uuid],success=reply.result.success,failure_reason=reply.result.failure_reason,status=reply.status,base_pose=self.base())
    if not reply.result.success:raise RuntimeError(reply.result.failure_reason)
    if self.get_parameter('transport_probe').value:
     self.sleep_sim(12);self.finished=True;self.event('focused_transport_complete',mode=self.get_parameter('transport_probe').value,physical_acceptance='independent only; payload remains held, no delivery claim');self.status('FOCUSED_COMPLETE');return
    self.anchor_placed(cls);self.sleep_sim(10);self.states[cls]['stability_wait_complete']=True;self.publish_states();self.event('subtask_wait_complete',note='runtime wait and scene checks only; physical acceptance belongs to independent evaluator',base_pose=self.base())
    if cls=='mustard_bottle':self.restore_loaded_profile()
    if target.get('post_release_base_backup_m',0)>0:self.empty_clearance(float(target['post_release_base_backup_m']))
   self.sleep_sim(self.config['final_all_objects_stability_sim_s']);self.finished=True;self.event('sequence_complete',objects=self.states,base_pose=self.base());self.status('COMPLETE',physical_acceptance='requires independent evaluator')
  except Exception as e:
   if self.active_handle is not None:
    try:self.wait(self.active_handle.cancel_goal_async(),5,False)
    except Exception:pass
   self.finished=True;self.event('sequence_failed',reason=str(e));self.status('FAILED',reason=str(e));self.get_logger().error(str(e))
  finally:
   self.feedback_token=None
   self.active_handle=None
   self.busy=False
 def empty_clearance(self,distance):
  if not 0<distance<=.25:raise RuntimeError('Empty base retreat outside existing bounded distance')
  if self.scene().robot_state.attached_collision_objects:raise RuntimeError('Empty retreat rejected: attached payload')
  if not self.joint_window.snapshot(self.now(),False)['ready']:raise RuntimeError('Empty retreat requires fresh coherent conflict-free state')
  names=['ur5e_'+s+'_joint' for s in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];now=self.now()
  for name,expected in zip(names,[0.,-1.5708,1.5708,0.,0.,0.]):
   value,stamp=self.joints.get(name,(float('nan'),-1.))
   if not math.isfinite(value) or not -.02<=now-stamp<.5 or abs(value-expected)>.10:raise RuntimeError('Empty retreat requires fresh measured stowed arm')
  left=self.joints.get('finger_left_joint',(float('nan'),-1));right=self.joints.get('finger_right_joint',(float('nan'),-1))
  if not all(math.isfinite(x[0]) and -.02<=now-x[1]<.5 for x in [left,right]) or .01+left[0]+right[0]<.10:raise RuntimeError('Empty retreat requires actual open gripper')
  if not self.backup.wait_for_server(timeout_sec=5):raise RuntimeError('Nav2 BackUp unavailable')
  goal=BackUp.Goal();goal.target.x=distance;goal.speed=.05;goal.time_allowance.sec=20
  if hasattr(goal,'disable_collision_checks'):goal.disable_collision_checks=False
  before=self.base();self.event('empty_base_clearance_start',base_pose=before,distance_m=distance,speed_m_s=.05,policy='existing Nav2 collision-checked BackUp, empty/open/stowed only; no home goal')
  handle=self.wait(self.backup.send_goal_async(goal),5)
  if not handle.accepted:raise RuntimeError('Empty base retreat rejected')
  self.owned_backup_handle=handle
  result=self.wait(handle.get_result_async(),30);self.owned_backup_handle=None
  self.event('empty_base_clearance_result',status=result.status,error_code=result.result.error_code,base_pose=self.base())
  if result.status!=4 or result.result.error_code!=0:raise RuntimeError('Collision-checked empty base retreat failed')
  time.sleep(.5)
 def wait_for_subtask_result(self,handle):
  goal_id=[int(v) for v in handle.goal_id.uuid]
  future=handle.get_result_async()
  started=time.monotonic()
  first_feedback_deadline=started+40.
  while not future.done() and time.monotonic()<first_feedback_deadline:
   evidence=self.first_useful_feedback
   if evidence and evidence[0]==goal_id:
    self.event('action_first_progress',goal_id=goal_id,step=evidence[2],
               elapsed_s=max(0.,evidence[1]-started))
    break
   if not rclpy.ok() or self.stop_requested or self.state_fault:
    raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
   time.sleep(.025)
  else:
   if not future.done():
    self.event('action_first_progress_deadline',goal_id=goal_id,wait_s=time.monotonic()-started,
               reason='accepted goal did not report a useful BT stage',result_pending=True)
    raise RuntimeError('SUBTASK_FIRST_PROGRESS_DEADLINE')
  last_sim=self.now()
  last_clock_progress=time.monotonic()
  final_deadline=started+900.
  while rclpy.ok() and not future.done() and time.monotonic()<final_deadline:
   if self.stop_requested or self.state_fault:
    raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
   observed_sim=self.now()
   sampled=time.monotonic()
   if observed_sim>last_sim:
    last_sim=observed_sim
    last_clock_progress=sampled
   elif sampled-last_clock_progress>=45.:
    self.event('active_goal_clock_stall',goal_id=goal_id,clock_sim_s=last_sim,
               no_clock_progress_wall_s=sampled-last_clock_progress,last_step=self.latest_feedback_step)
    raise RuntimeError('ACTIVE_GOAL_SIM_CLOCK_STALLED')
   time.sleep(.025)
  return self.wait(future,0.)
 def feedback(self,msg,token=None):
  if token!=self.feedback_token:return
  m=msg.feedback
  goal_id=[int(v) for v in msg.goal_id.uuid]
  self.latest_feedback_step=m.current_step
  if self.first_useful_feedback is None and m.current_step not in ('','IDLE'):
   self.first_useful_feedback=(goal_id,time.monotonic(),m.current_step)
  self.event('bt_feedback',goal_id=goal_id,phase=m.current_phase,step=m.current_step,index=m.step_index)
  if m.current_phase=='PICK_PHASE' and m.current_step=='RETREAT':self.states[self.active]['state']='HELD';self.publish_states()
 def return_observation_checkpoint(self,index):
  # The return pickup scan was genuinely ambiguous. Move EMPTY to the
  # already verified observation waypoint, rather than select a map mode.
  # This is NOT HOME(-4,0), and never resets world, robot, objects or clock.
  if self.scene().robot_state.attached_collision_objects:raise RuntimeError('Return observation requires empty gripper')
  import sys
  sys.path.insert(0,os.environ['MIE1075_MISSION_TOOLS'])
  from three_object_navigation_prelude import InitialNavigationCheckpoint
  from nav2_msgs.action import NavigateToPose
  from rosidl_runtime_py.convert import message_to_ordereddict
  class ReturnObservation(InitialNavigationCheckpoint):
   def evidence(self,event,**values):
    row={'event':event,'clock_sim':self.node.now(),'source':'continuous_return_observation_checkpoint','require_hold':False,**values}
    with (self.folder/'navigation_events.jsonl').open('a') as stream:stream.write(json.dumps(row)+'\n');stream.flush()
  nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
  if not nav.wait_for_server(timeout_sec=10):raise RuntimeError('Return observation Nav2 unavailable')
  yaw=float(self.get_parameter('return_checkpoint_yaw').value)
  if not math.isfinite(yaw) or abs(yaw)>math.pi:raise RuntimeError('Invalid return checkpoint yaw')
  self.event('return_observation_start',base_pose=self.base(),waypoint=[2.5,2.5,yaw],reason='saved pickup scans have distinct safe modes; do not weaken ambiguity gates')
  check=ReturnObservation(self,self.folder,nav,(2.5,2.5,yaw),100+index,
                          correction_service='/stage3/relocalize_return_checkpoint');self.route_checkpoint=check
  while True:
   if self.stop_requested or self.state_fault:
    if check.handle:check.handle.cancel_goal_async()
    raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
   odom=[{'msg':message_to_ordereddict(self.odom),'wall':self.odom_wall}] if self.odom else []
   amcl=[{'msg':message_to_ordereddict(self.amcl),'wall':self.amcl_wall}] if self.amcl else []
   if check.tick(odom,amcl):break
   time.sleep(.05)
  previous=self.folder/('initial_navigation_checkpoint_'+str(100+index)+'.json');dest=self.folder/('return_observation_checkpoint_'+str(index)+'.json')
  if dest.exists():raise RuntimeError('Duplicate return observation evidence')
  previous.rename(dest)
  # Receiving AMCL is not proof that TF or planning-scene subscribers have
  # processed it. Wait for the actual consumers; no new physical reset.
  until=time.monotonic()+8;alignment=None
  from scipy.spatial.transform import Rotation
  from geometry_msgs.msg import Pose
  while time.monotonic()<until:
   q=self.base()
   if math.hypot(q[0]-check.published[0],q[1]-check.published[1])>.05 or abs(math.remainder(q[2]-check.published[2],2*math.pi))>.03:time.sleep(.05);continue
   tf=self.tf.lookup_transform('base_footprint','map',Time());p=Pose();p.position.x,p.position.y,p.position.z=7.525,1.35,.865;p.orientation.w=1.;wanted=do_transform_pose(p,tf).position
   snapshots={'central':self.scene(),'optimizer':self.read_scene(self.optimizer_scene,1023,'return_optimizer_alignment')};alignment={}
   for owner,scene in snapshots.items():
    obj=next((o for o in scene.world.collision_objects if o.id=='kitchen_east_counter__top'),None)
    if obj is None or not obj.primitive_poses or scene.robot_state.attached_collision_objects:alignment[owner]=None;continue
    r=obj.pose.orientation;v=obj.primitive_poses[0].position;rot=Rotation.from_quat([r.x,r.y,r.z,r.w]);delta=rot.apply([v.x,v.y,v.z]);actual=[getattr(obj.pose.position,k)+delta[i] for i,k in enumerate('xyz')];alignment[owner]={'position_base':actual,'error_m':math.sqrt(sum((actual[i]-getattr(wanted,k))**2 for i,k in enumerate('xyz'))),'placed_object_errors_m':{},'attached_ids':[o.object.id for o in scene.robot_state.attached_collision_objects]}
    for stored in self.anchor.values():
     expected=do_transform_pose(stored.pose,tf).position
     for identity in [stored.id,'placed_uncertainty_'+stored.id]:
      placed=next((o for o in scene.world.collision_objects if o.id==identity),None);alignment[owner]['placed_object_errors_m'][identity]=math.sqrt(sum((getattr(placed.pose.position,k)-getattr(expected,k))**2 for k in 'xyz')) if placed else None
   if all(v is not None and v['error_m']<.025 and all(e is not None and e<.025 for e in v['placed_object_errors_m'].values()) for v in alignment.values()):break
   time.sleep(.1)
  else:raise RuntimeError('Measured return correction not processed by base TF and both planning scenes')
  self.event('return_consumers_synchronized',base_pose=self.base(),measured_laser_pose=check.published,static_counter_alignment=alignment,policy='fresh measurement received by TF and scene consumers, no GT input')
  self.event('return_observation_complete',base_pose=self.base(),evidence=str(dest),truth_used=False)
 def initial_route(self):
  # Loaded lazily from tracked canonical tools; exact RC4 route implementation.
  import sys
  sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'tools'))
  # Installed copies have another depth: canonical path is explicit by design.
  sys.path.insert(0,os.environ['MIE1075_MISSION_TOOLS'])
  from three_object_navigation_prelude import InitialNavigationCheckpoint
  from nav2_msgs.action import NavigateToPose
  from rosidl_runtime_py.convert import message_to_ordereddict
  nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
  if not nav.wait_for_server(timeout_sec=90):raise RuntimeError('Nav2 unavailable')
  for i,waypoint in enumerate([(0.,2.5,0.),(2.5,2.5,0.)]):
   check=InitialNavigationCheckpoint(self,self.folder,nav,waypoint,i);self.route_checkpoint=check
   while True:
    if self.stop_requested or self.state_fault:
     if check.handle:check.handle.cancel_goal_async()
     raise RuntimeError(self.state_fault or 'USER_STOP_REQUESTED')
    odom=[{'msg':message_to_ordereddict(self.odom),'wall':self.odom_wall}] if self.odom else []
    amcl=[{'msg':message_to_ordereddict(self.amcl),'wall':self.amcl_wall}] if self.amcl else []
    if check.tick(odom,amcl):break
    time.sleep(.05)
  self.event('initial_route_complete',base_pose=self.base())

def main():
 rclpy.init();node=ContinuousMission();executor=MultiThreadedExecutor(num_threads=3);executor.add_node(node)
 try:executor.spin()
 finally:
  node.stop_requested=True
  executor.shutdown()
  for worker in (node.mission_worker,node.map_worker):
   if worker is not None:worker.join()
  node.initial_inputs.close();node.events.close();node.destroy_node();rclpy.try_shutdown()
