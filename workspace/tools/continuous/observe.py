#!/usr/bin/env python3
"""Independent continuous evidence and abort-only evaluator. Never corrects control poses."""
import os,sys,json,time,threading,subprocess,math,gc,errno
from collections import deque
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from stage3_durable_evidence import Journal,RecordedList,atomic_json
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState,LaserScan
from nav_msgs.msg import Odometry,OccupancyGrid
from geometry_msgs.msg import Twist
from moveit_msgs.msg import RobotTrajectory
from control_msgs.msg import JointTrajectoryControllerState
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"continuous_final"))
from transport_geometry import measure as measure_transport
from rosgraph_msgs.msg import Clock
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from rclpy.qos import qos_profile_action_status_default
from rosidl_runtime_py.convert import message_to_ordereddict
from tf2_ros import Buffer,TransformListener
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.contacts_pb2 import Contacts
from google.protobuf.json_format import MessageToDict
folder=Path(os.environ['GRASP_EVIDENCE'])
journal=Journal(folder/'continuous_journal')
bounded_journal=os.environ.get('MIE1075_R4_BOUNDED_EVIDENCE')=='1'
# Source-time pose matching has its own four-second list fed by pose_capture.
# Other streams use only the current row, or eight recent FK transforms.
streams={k:RecordedList(journal,k,max_retained=8 if bounded_journal and k!='poses' else None) for k in ['poses','contacts','odom','joints','clock','perception','requests','status','object_states','laser_scans','tf_snapshots','environment_contacts','mission_events','transport_monitor','cmd_vel','cmd_vel_nav','execution_trajectories','controller_states']};rclpy.init();n=rclpy.create_node('continuous_independent_evaluator',parameter_overrides=[Parameter('use_sim_time',value=True)]);start=time.monotonic();status=None;abort_reason=None;abort_future=None;active_goal=None;current_phase=None;current_step=None;active_class=None;closed=False
latest_costmap=None
def costmap_update(msg):
 global latest_costmap
 latest_costmap=msg
n.create_subscription(OccupancyGrid,'/global_costmap/costmap',costmap_update,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
buffer=Buffer();listener=TransformListener(buffer,n);abort_client=n.create_client(CancelGoal,'/pick_place_mission/_action/cancel_goal');supervisor_stop=n.create_client(Trigger,'/continuous/stop')
def abort(reason):
 global abort_reason,abort_future
 if abort_reason:return
 abort_reason=reason;atomic_json(folder/'evaluation_abort.json',{'reason':reason,'wall_unix':time.time(),'sim':n.get_clock().now().nanoseconds*1e-9,'intervention':'independent abort only, never pose correction; cannot count as autonomous success'})
 if supervisor_stop.service_is_ready():supervisor_stop.call_async(Trigger.Request())
 if active_goal is not None and abort_client.service_is_ready():
  q=CancelGoal.Request();q.goal_info.goal_id.uuid=active_goal;abort_future=abort_client.call_async(q)
joint_record_times={}
def record(kind,msg):
 global status
 row={'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'msg':message_to_ordereddict(msg)}
 if kind=='joints':
  key=tuple(msg.name);previous=joint_record_times.get(key,-1)
  if row['wall']-previous<.1:return
  joint_record_times[key]=row['wall']
 if kind=='controller_states' and streams[kind] and row['wall']-streams[kind][-1]['wall']<.05:return
 if kind in ['odom','clock'] and streams[kind] and row['wall']-streams[kind][-1]['wall']<.1:return
 streams[kind].append(row)
 if kind=='status':status=json.loads(msg.data)
for kind,topic,typ,qos in [('odom','/odom',Odometry,qos_profile_sensor_data),('joints','/joint_states',JointState,qos_profile_sensor_data),('clock','/clock',Clock,qos_profile_sensor_data),('perception','/perception/result',String,20),('requests','/perception/request',String,20),('status','/continuous/status',String,10),('object_states','/continuous/object_states',String,10),('cmd_vel','/cmd_vel',Twist,qos_profile_sensor_data),('cmd_vel_nav','/cmd_vel_nav',Twist,qos_profile_sensor_data),('execution_trajectories','/stage3/execution_trajectory',RobotTrajectory,20),('controller_states','/joint_trajectory_controller/controller_state',JointTrajectoryControllerState,qos_profile_sensor_data)]:n.create_subscription(typ,topic,lambda msg,k=kind:record(k,msg),qos)
def mission_event(msg):
 global active_goal,current_step,current_phase,active_class
 row=json.loads(msg.data);streams['mission_events'].append(row)
 if row['event'] in ['subtask_start','action_result','empty_base_clearance_result'] and latest_costmap is not None:
  dest=folder/'costmap_snapshots';dest.mkdir(exist_ok=True);atomic_json(dest/(str(time.monotonic_ns())+'_'+str(row.get('active_class'))+'_'+row['event']+'.json'),{'event':row,'map':message_to_ordereddict(latest_costmap),'kind':'actual Nav2 full occupancy costmap, observer only'})
 if row['event']=='action_accepted':active_goal=row['goal_id'];current_step=None;current_phase=None
 if row['event']=='action_result':active_goal=None;current_step=None;current_phase=None
 if row['event']=='subtask_start':active_class=row['active_class'];active_goal=None;current_step=None;current_phase=None
 if row['event']=='bt_feedback':
  if active_goal is None or row.get('goal_id')!=active_goal or row.get('active_class')!=active_class:return
  current_step=row['step'];current_phase=row['phase']
n.create_subscription(String,'/continuous/events',mission_event,20)
if (os.environ.get('MIE1075_R5_ISOLATED_GRIPPER')=='1' or
    os.environ.get('MIE1075_R5_ISOLATED_PICKUP_PLAN')=='1'):
 streams['move_group_action_status']=RecordedList(journal,'move_group_action_status',max_retained=8)
 def move_group_action_status(message):
  record('move_group_action_status',message)
 n.create_subscription(GoalStatusArray,'/move_action/_action/status',move_group_action_status,
                       qos_profile_action_status_default)
if os.environ.get('MIE1075_R5_OWNED_TEA_REDOCK_STOW')=='1':
 streams['execute_action_status']=RecordedList(journal,'execute_action_status',max_retained=8)
 def execute_action_status(message):
  record('execute_action_status',message)
 n.create_subscription(GoalStatusArray,'/execute_trajectory/_action/status',execute_action_status,
                       qos_profile_action_status_default)
gz=GzNode();topics=[]
def subscribe(kind,topic,callback):assert gz.subscribe(kind,topic,callback);topics.append(topic)
def poses(msg):
 now=time.monotonic()
 if closed or (streams['poses'] and now-streams['poses'][-1]['wall']<(.02 if os.environ.get('CONTINUOUS_LOADED_PROFILE_REQUIRED')=='true' else .05)):return
 selected=[MessageToDict(p,preserving_proto_field_name=True) for p in msg.pose if p.name in ['salt_jar','mustard_bottle','tea_box','mobile_manipulator']];streams['poses'].append({'wall':now,'sim':n.get_clock().now().nanoseconds*1e-9,'source_sim':msg.header.stamp.sec+msg.header.stamp.nsec*1e-9,'poses':selected})
pose_worker=None;pose_worker_log=None;pose_record_count=0
if os.environ.get('CONTINUOUS_LOADED_PROFILE_REQUIRED')=='true':
 # Contact callbacks share the Python GIL. Physical source sampling must not
 # disappear behind their work; this worker only records, never controls.
 pose_worker_log=(folder/'pose_capture.log').open('w');pose_worker=subprocess.Popen([sys.executable,str(Path(__file__).resolve().parents[1]/'continuous_final/pose_capture.py'),'--folder',str(folder),'--seconds',str(int(os.environ.get('GRASP_SECONDS','2400'))+60),'--parent-pid',str(os.getpid())],stdout=pose_worker_log,stderr=subprocess.STDOUT)
 def pose_tail_update():
  global pose_record_count
  file=folder/'pose_capture_tail.json'
  if pose_worker.poll() is not None:
   abort('dedicated independent pose worker exited during mission')
   return
  try:
   value = json.loads(file.read_text())
  except OSError as error:
   # DrvFs can temporarily deny an open racing the writer's atomic replace.
   if error.errno not in (errno.ENOENT, errno.ENODATA):
    raise
   return
  except json.JSONDecodeError:
   return
  incoming=value['rows']
  if incoming:
   # Keep recent source history after the worker publishes a new tail.
   # The FK subscriber can lag the independent Gazebo subscriber.
   earliest=incoming[-1]['source_sim']-4.
   retained=[row for row in streams['poses']
             if earliest <= row['source_sim'] < incoming[0]['source_sim']]
   streams['poses'][:] = retained+incoming
  pose_record_count = value['records']
 n.create_timer(.04,pose_tail_update)
else:subscribe(Pose_V,'/world/simple_maze/pose/info',poses)
manifest=json.loads((folder/'manifest.json').read_text())
native_payload_contact=manifest.get('native_payload_contact',False)
last_contact={}
def contact(msg,cls):
 if closed:return
 now=time.monotonic();pairs=tuple(sorted((c.collision1.name,c.collision2.name) for c in msg.contact));previous=last_contact.get(cls,(-1,None))
 for a,b in pairs:
  other=b if a.startswith(cls+'::') else a
  if 'mobile_manipulator::' in other and 'finger_left' not in other and 'finger_right' not in other:abort('unintended non-fingertip payload contact: '+other)
 if now-previous[0]<.05 and pairs==previous[1]:return
 last_contact[cls]=(now,pairs);streams['contacts'].append({'class':cls,'wall':now,'sim':n.get_clock().now().nanoseconds*1e-9,'msg':MessageToDict(msg,preserving_proto_field_name=True),'sampling':'20Hz plus every contact-pair transition'})
if not native_payload_contact:
 for cls in ['salt_jar','mustard_bottle','tea_box']:
  subscribe(Contacts,'/world/simple_maze/model/'+cls+'/link/link/sensor/stage3_contact/contact',lambda msg,c=cls:contact(msg,c))
audit=manifest.get('evaluation_only_contact_sensors',[]);last_environment={};environment_receptions={}
def environment_contact(msg,topic):
 if closed:return
 now=time.monotonic();sim=n.get_clock().now().nanoseconds*1e-9;counter=environment_receptions.setdefault(topic,{'count':0,'first_wall':now,'first_sim':sim});counter.update(count=counter['count']+1,last_wall=now,last_sim=sim);pairs=tuple(sorted((c.collision1.name,c.collision2.name) for c in msg.contact));old=last_environment.get(topic,(-1,None))
 if pairs and any('mobile_manipulator::' in a or 'mobile_manipulator::' in b for a,b in pairs):abort('forbidden robot/environment contact: '+str(pairs))
 if now-old[0]<.05 and old[1]==pairs:return
 last_environment[topic]=(now,pairs);streams['environment_contacts'].append({'wall':now,'sim':n.get_clock().now().nanoseconds*1e-9,'topic':topic,'msg':MessageToDict(msg,preserving_proto_field_name=True)})
for item in audit:subscribe(Contacts,item['topic'],lambda msg,t=item['topic']:environment_contact(msg,t))
native_audit_path=folder/'native_physical_evidence.jsonl'
native_audit_stream=None
native_audit_offset=0
native_audit_counts={}
audit_topics={item['topic'] for item in audit}
def ingest_native_evidence():
 global native_audit_stream,native_audit_offset
 if not manifest.get('native_physical_evidence'):return
 while True:
  try:
   if native_audit_stream is None:native_audit_stream=native_audit_path.open('rb')
   native_audit_stream.seek(native_audit_offset)
   raw=native_audit_stream.readline()
  except OSError as error:
   if error.errno not in (errno.ENOENT,errno.ENODATA):raise
   if native_audit_stream is not None:native_audit_stream.close()
   native_audit_stream=None
   return
  if not raw.endswith(b'\n'):return
  record=json.loads(raw);kind=record.pop('kind')
  if kind=='environment_contacts':
   topic=record['topic']
   if topic not in audit_topics:
    raise ValueError('Native contact source outside configured independent audit: '+topic)
   for contact in record['msg'].get('contact',[]):
    names=[contact.get(key,{}).get('name','') for key in ('collision1','collision2')]
    if any('mobile_manipulator::' in name for name in names):
     abort('forbidden robot/environment contact from native physics: '+str(names))
  elif kind=='contacts':
   cls=record.get('class')
   if not native_payload_contact or cls not in ('salt_jar','mustard_bottle','tea_box'):
    raise ValueError('Unexpected native payload contact source')
   topic='native_payload_contact/'+cls
   for item in record['msg'].get('contact',[]):
    first=item.get('collision1',{}).get('name','')
    second=item.get('collision2',{}).get('name','')
    if first.startswith(cls+'::'):
     other=second
    elif second.startswith(cls+'::'):
     other=first
    else:
     raise ValueError('Native payload source has a wrong collision identity')
    if 'mobile_manipulator::' in other and 'finger_left' not in other and 'finger_right' not in other:
     abort('unintended non-fingertip payload contact: '+other)
  elif kind=='joints':
   topic=record.get('topic','native_finger_joint_position')
   if topic not in ('native_finger_joint_position','native_arm_joint_position'):
    raise ValueError('Unexpected native joint evidence topic: '+topic)
  else:
   raise ValueError('Unexpected native physical evidence kind: '+kind)
  record['source_sim']=record['sim']
  record['evidence_source']='Gazebo physics entity components'
  record['received_monotonic_s']=time.monotonic()
  streams[kind].append(record)
  native_audit_counts[topic]=native_audit_counts.get(topic,0)+1
  native_audit_offset+=len(raw)
pending_laser = deque()
last_laser_receipt = -math.inf

def scan(m):
 global last_laser_receipt
 now=time.monotonic()
 if now-last_laser_receipt<.2:return
 last_laser_receipt=now
 pending_laser.append((m, {'wall':now,'sim':n.get_clock().now().nanoseconds*1e-9,
                           'msg':message_to_ordereddict(m),'transforms':{}}))

def flush_laser_transforms(force=False):
 now=time.monotonic()
 while pending_laser:
  m,row=pending_laser[0]
  required=[('map','base_footprint'),('base_footprint',m.header.frame_id)]
  for parent,child in [*required,('odom','base_footprint')]:
   key=parent+'<-'+child
   if key in row['transforms']:continue
   try:
    row['transforms'][key]=message_to_ordereddict(buffer.lookup_transform(parent,child,Time.from_msg(m.header.stamp)))
   except Exception:
    continue
  age=now-row['wall']
  complete=all(parent+'<-'+child in row['transforms'] for parent,child in required)
  if not force and not complete and age<3.:return
  row['transform_wait_wall_s']=age
  row['exact_source_transforms_complete']=complete
  streams['laser_scans'].append(row)
  pending_laser.popleft()

n.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
n.create_timer(.08,flush_laser_transforms)
def tf_snapshots():
 row={'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'transforms':{}}
 for parent,child in [('map','base_footprint'),('map','ur5e_tool0'),('base_footprint','ur5e_tool0')]:
  try:row['transforms'][parent+'<-'+child]=message_to_ordereddict(buffer.lookup_transform(parent,child,Time()))
  except Exception:pass
 if row['transforms']:streams['tf_snapshots'].append(row)
 if active_goal is not None and current_phase=='PLACE_PHASE' and current_step in ['EXECUTE_PLACE','CLEAR_RELEASE','RETREAT_PLACE','STOW_ARM_PLACE'] and streams['poses'] and 'map<-base_footprint' in row['transforms']:
  physical=next((o for o in streams['poses'][-1]['poses'] if o['name']=='mobile_manipulator'),None)
  if physical:
   estimate=row['transforms']['map<-base_footprint']['transform']['translation'];actual=physical['position'];error=math.hypot(estimate['x']-actual.get('x',0),estimate['y']-actual.get('y',0))
   if error>.030:abort('independent stationary-placement localization discrepancy exceeds30mm: '+str(error))
transport_model=None;transport_last=None;transport_missing_since=None
def transport_monitor():
 global transport_model,transport_last,transport_missing_since
 if os.environ.get('CONTINUOUS_LOADED_PROFILE_REQUIRED')!='true' or active_class!='mustard_bottle' or active_goal is None:return
 path=folder/'mustard_loaded_navigation_model.json'
 if not path.exists():return
 if current_phase=='PLACE_PHASE' and current_step not in ['NAVIGATE_TO_PLACE','PRECISION_DOCK','LOCALIZE_DOCK','HOLD_SUPPORTED_ARM']:return # Include loaded precision docking; end before placement arm extension.
 if transport_model is None:transport_model=json.loads(path.read_text())
 try:
  tf=buffer.lookup_transform('base_footprint','ur5e_tool0',Time());stamp=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9
  if stamp==transport_last:return
  # Latest FK may be newer than asynchronous Gazebo delivery. Use a recent
  # buffered FK which is bracketed by physical pose timestamps.
  candidates=[r['transforms']['base_footprint<-ur5e_tool0'] for r in streams['tf_snapshots'][-8:] if 'base_footprint<-ur5e_tool0' in r['transforms']]
  value=None
  for candidate in reversed(candidates):
   st=candidate['header']['stamp'];t=st['sec']+st['nanosec']*1e-9
   if transport_last is not None and t<=transport_last:continue
   value=measure_transport(streams['poses'],candidate,transport_model['attached_object']['object'])
   if value:break
  if not value:
   if transport_missing_since is None:transport_missing_since=time.monotonic()
   if time.monotonic()-transport_missing_since>2:abort('independent loaded transport measurement unavailable >2wall seconds')
   return
  transport_missing_since=None;transport_last=value['source_sim'];value.update(sim=n.get_clock().now().nanoseconds*1e-9,wall=time.monotonic(),step=current_step,phase=current_phase)
  streams['transport_monitor'].append(value)
  if value['relative_axis_error_deg']>=90:abort('mustard semantic cap axis inverted relative to runtime model')
  if value['analytic_containment_margin_m']<.0005:abort('mustard left predeclared positive-padded transport model: margin '+str(value['analytic_containment_margin_m']))
  if any(value['base_bounds_min'][i]<-v or value['base_bounds_max'][i]>v for i,v in enumerate([.505,.36])):abort('mustard projection exceeds existing Nav2 footprint')
 except Exception as e:abort('independent loaded transport geometry error: '+str(e))
n.create_timer(.2,transport_monitor)
n.create_timer(.05,ingest_native_evidence)
n.create_timer(.2,tf_snapshots);client=n.create_client(Trigger,'/continuous/start');requested=False;result=None;last_sync=0;stop_observe_start=None;stop_still_since=None
try:
 while rclpy.ok():
  rclpy.spin_once(n,timeout_sec=.05);now=time.monotonic();sim=n.get_clock().now().nanoseconds*1e-9
  if now-start>12 and not (folder/'gazebo_topics.json').exists():atomic_json(folder/'gazebo_topics.json',gz.topic_list())
  if now-start>25 and not (folder/'contact_publishers.json').exists():
   infos=[]
   for item in audit:
    publishers,subscribers=gz.topic_info(item['topic']);infos.append({'topic':item['topic'],'publishers':len(publishers),'subscribers':len(subscribers)})
   if all(x['publishers']>0 for x in infos):atomic_json(folder/'contact_publishers.json',{'sensors':infos,'checked_sim':sim,'note':'Gazebo contact streams observed to emit contact events rather than empty heartbeat samples; publisher discovery is independent of subscriptions'})
  if now-last_sync>1:atomic_json(folder/'environment_contact_receptions.json',environment_receptions);journal.sync();atomic_json(folder/'journal_checkpoint.json',{'wall':now,'sim':sim,'records':{k:(pose_record_count if k=='poses' and pose_worker else v.records_appended) for k,v in streams.items()}});last_sync=now
  if abort_reason:
   if abort_future is None or abort_future.done():result={'status':'EVALUATION_ABORT','reason':abort_reason};break
  required_pose_entities={'salt_jar','mustard_bottle','tea_box','mobile_manipulator'}
  latest_source_pose=streams['poses'][-1] if streams['poses'] else None
  evidence_ready=bool(latest_source_pose and len(streams['poses'])>=3 and
                      now-latest_source_pose['wall']<1. and
                      -.06 <= sim-latest_source_pose['source_sim'] < .3 and
                      required_pose_entities.issubset({body.get('name') for body in latest_source_pose['poses']}))
  if os.environ.get('CONTINUOUS_PROBE')=='1':
   if now-start>75:result={'status':'STARTUP_PROBE_ONLY','physical_success':False};break
  elif not requested and not evidence_ready and now-start>95:
   result={'status':'INFRASTRUCTURE_INVALID','reason':'No fresh complete independent world pose stream before start',
           'record_count':pose_record_count if pose_worker else len(streams['poses']),
           'wall_unix':time.time(),'sim':sim,'mission_request_sent':False}
   atomic_json(folder/'pre_motion_evidence_failure.json',result);break
  elif not requested and evidence_ready and now-start>35 and client.service_is_ready() and (os.environ.get('CONTINUOUS_RECORD','1')=='0' or Path(os.environ['CONTINUOUS_CAPTURE_METADATA']).exists()):
   atomic_json(folder/'initial_request.json',{'wall':now,'sim':sim,'request':'/continuous/start','truth_used':False,'independent_evidence_ready':True,'world_sample_source_sim_s':latest_source_pose['source_sim']});future=client.call_async(Trigger.Request());requested=True
  if requested and future.done() and not future.result().success:raise RuntimeError(future.result().message)
  if status and status['status']=='FAILED' and status.get('reason')=='USER_STOP_REQUESTED':
   if stop_observe_start is None:stop_observe_start=now
   latest=streams['odom'][-1] if streams['odom'] else None;still=False
   if latest:
    od=latest['msg'];stamp=od['header']['stamp'];age=sim-stamp['sec']-stamp['nanosec']*1e-9;tw=od['twist']['twist'];still=-.02<=age<=.5 and math.hypot(tw['linear']['x'],tw['linear']['y'])<=.01 and abs(tw['angular']['z'])<=.01
   if still and stop_still_since is None:stop_still_since=sim
   if not still:stop_still_since=None
   if stop_still_since is not None and sim-stop_still_since>=.3:result=dict(status,safe_stop_observed_stationary=True,stationary_sim_s=sim-stop_still_since);break
   if now-stop_observe_start>6:result=dict(status,safe_stop_observed_stationary=False,reason='stop did not establish measured stationary base within6wall seconds');break
  elif status and status['status'] in ['COMPLETE','FAILED','READINESS_COMPLETE','FOCUSED_COMPLETE']:result=status;break
finally:
 ingest_native_evidence()
 if native_audit_stream is not None:
  native_audit_stream.close()
  atomic_json(folder/'native_physical_evidence_ingest.json',native_audit_counts)
 flush_laser_transforms(force=True)
 if pose_worker:
  (folder/'pose_capture.stop').write_text(str(time.monotonic()))
  try:pose_worker.wait(timeout=5)
  except subprocess.TimeoutExpired:pose_worker.terminate();pose_worker.wait(timeout=3)
  if pose_worker.returncode!=0:result={'status':'INCOMPLETE','reason':'independent pose worker did not finalize','prior_result':result}
  pose_worker_log.close()
 atomic_json(folder/'continuous_observer_result.json',result or {'status':'INCOMPLETE'});journal.sync();closed=True
 for topic in topics:gz.unsubscribe(topic)
 time.sleep(.2);del gz;gc.collect();n.destroy_node();rclpy.try_shutdown()
