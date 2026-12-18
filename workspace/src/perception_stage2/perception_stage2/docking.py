"""Stage3 laser-feedback docking. No Gazebo/model-pose inputs.

Nav2 performs transport. This controller only closes the final short docking
error, using the known kitchen map, observed laser surfaces, footprint checks,
fresh physical finger contacts, bounded pulses and a wall-clock deadline.
"""
import json,math,time,threading,os
from collections import Counter,deque
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup,ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import LaserScan,JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
from ros_gz_interfaces.msg import Contacts
from std_srvs.srv import Empty,Trigger
from tf2_ros import Buffer,TransformListener,TransformException

def wrap(v):return (v+math.pi)%(2*math.pi)-math.pi
def planar(t):
 t=t.transform;q=t.rotation;return np.array([t.translation.x,t.translation.y,Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[2]])
def transform(points,q):
 c,s=np.cos(q[2]),np.sin(q[2]);return points@np.array([[c,s],[-s,c]])+q[:2]
def predict_odometry(pose,previous,current):
 c,s=math.cos(previous[2]),math.sin(previous[2]);local=np.array([[c,s],[-s,c]])@(current[:2]-previous[:2]);xy=transform(local[None,:],pose)[0]
 return np.array([xy[0],xy[1],pose[2]+wrap(current[2]-previous[2])])
class Docking(Node):
 def __init__(self):
  super().__init__('stage3_laser_docking');self.declare_parameter('payload_contact_name','workpiece');self.declare_parameter('delivery_dock_y',-3.18);self.declare_parameter('continuous_mode',False);self.declare_parameter('delivery_dock_pose',[0.,0.,0.]);self.declare_parameter('pickup_dock_pose',[0.,0.,0.]);self.declare_parameter('continuous_visual_reference',False);self.declare_parameter('include_base_front_offset',False);self.declare_parameter('transport_wrist3',0.0);self.declare_parameter('transport_joints',[0.0,-1.5708,1.5708,0.0,0.0,0.0]);self.declare_parameter('scene_file','');self.declare_parameter('evidence_dir','');self.scans=deque(maxlen=12);self.buffer=Buffer();self.listener=TransformListener(self.buffer,self);self.lock=threading.Lock();self.latest_contact=-1.;self.both=False;self.joints={};self.reference=None
  self.counter_observation_attempts=int(self.declare_parameter('counter_observation_attempts',1).value);assert self.counter_observation_attempts in (1,2)
  self.reliability_mode=self.declare_parameter('reliability_mode','off').value
  if self.reliability_mode not in ('off','fixed','svm','always'):
   raise ValueError('Unsupported localization reliability mode')
  self.reliability_model=None
  self.reliability_scan_receipts={}
  self.pickup_anchor=None
  self.pickup_route_anchor=None
  self.pickup_checkpoint_odom_seed=bool(self.declare_parameter('pickup_checkpoint_odom_seed',False).value)
  self.initial_odom_checkpoint=bool(self.declare_parameter('initial_odom_checkpoint',False).value)
  self.declared_start_prior=np.array(self.declare_parameter('documented_start_prior',[0.,0.,0.]).value)
  self.start_odom_anchor=None
  self.first_route_checkpoint=True
  self.route_anchor_enabled=os.environ.get('MIE1075_R7_ROUTE_CHECKPOINT_ANCHOR')=='1'
  self.route_anchor=None
  self.eastbound_checkpoint_count=0
  if self.reliability_mode=='svm':
   from .localization_features import FIELDS
   from .decision_scores import DecisionModel
   weight=self.declare_parameter('reliability_checkpoint','').value
   self.reliability_model=DecisionModel(weight,'localization_reliability_v1',FIELDS)
  self.require_checkpoint_tf=bool(self.declare_parameter('require_checkpoint_tf',False).value)
  self.checkpoint_measurements=deque(maxlen=32)
  self.checkpoint_scan_receipts=deque(maxlen=96)
  if self.require_checkpoint_tf:
   self.amcl_updates=self.create_client(Empty,'/request_nomotion_update')
   self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.receive_amcl_pose,10)
  self.force_counter_proposal=bool(self.declare_parameter('force_counter_proposal',False).value)
  self.informative_counter_reobserve=bool(self.declare_parameter('informative_counter_reobserve',False).value)
  self.validate_visible_initial_modes=bool(self.declare_parameter('validate_visible_initial_modes',False).value)
  self.analytic_scan_jacobian=bool(self.declare_parameter('analytic_scan_jacobian',False).value)
  self.tf_wait_timeout=float(self.declare_parameter('tf_wait_timeout',0.).value);assert 0<=self.tf_wait_timeout<=.2
  self.retry_unavailable_scan_tf=bool(self.declare_parameter('retry_unavailable_scan_tf',False).value)
  self.require_stationary_start=bool(self.declare_parameter('require_stationary_start',False).value);self.base_odom=None
  if self.require_stationary_start:self.create_subscription(Odometry,'/odom',self.base_odometry,qos_profile_sensor_data)
  self.declare_parameter('reject_regressive_joint_states',False);self.reject_regressive_joint_states=bool(self.get_parameter('reject_regressive_joint_states').value)
  self.state_trace_enabled=os.environ.get('STAGE4_STATE_TRACE')=='1';self.state_trace=deque(maxlen=6000);self.state_meta={};self.state_counts={'callbacks':0,'regressions':0};self.state_trace_last=0.
  self.create_subscription(LaserScan,'/scan',self.receive_scan,qos_profile_sensor_data)
  self.create_subscription(Contacts,'/stage3/contacts',self.contacts,qos_profile_sensor_data)
  self.create_subscription(JointState,'/joint_states',self.joint_state,qos_profile_sensor_data)
  self.cancel_motion=threading.Event();self.command_lock=threading.Lock();self.stop_group=ReentrantCallbackGroup();self.create_service(Trigger,'/stage3/stop_docking',self.stop_docking,callback_group=self.stop_group)
  self.pub=self.create_publisher(PoseWithCovarianceStamped,'/initialpose',10);self.cmd=self.create_publisher(Twist,'/cmd_vel',10)
  self.group=MutuallyExclusiveCallbackGroup();self.create_service(Trigger,'/stage3/relocalize_dock',self.correct,callback_group=self.group);self.create_service(Trigger,'/stage3/relocalize_route_checkpoint',self.correct_checkpoint,callback_group=self.group);self.create_service(Trigger,'/stage3/relocalize_return_checkpoint',lambda req,res:self.correct_checkpoint(req,res,westbound_return=True),callback_group=self.group);self.create_service(Trigger,'/stage3/relocalize_continuous_delivery',self.correct_continuous_delivery,callback_group=self.group);self.create_service(Trigger,'/stage3/precise_dock',self.precise,callback_group=self.group);self.create_service(Trigger,'/stage3/precise_pickup',lambda req,res:self.precise(req,res,pickup=True),callback_group=self.group)
  if self.state_trace_enabled:self.create_service(Trigger,'/stage4/probe_freshness',self.probe_freshness,callback_group=self.group)
  self.boxes=json.loads(Path(self.get_parameter('scene_file').value).read_text())['boxes'];segments=[]
  for b in self.boxes:
   x,y,z=b['center'];sx,sy,sz=b['size']
   if not z-sz/2<=.352<=z+sz/2:continue
   x0,y0,x1,y1=x-sx/2,y-sy/2,x+sx/2,y+sy/2
   segments.extend([[u,v] for u,v in [([x0,y0],[x1,y0]),([x1,y0],[x1,y1]),([x1,y1],[x0,y1]),([x0,y1],[x0,y0])]])
  s=np.array(segments);self.reliability_segments=s;self.starts=s[:,0];self.delta=s[:,1]-self.starts;self.lens=np.sum(self.delta**2,axis=1)
  self.checkpoint_map=None;checkpoint_world=str(self.declare_parameter('checkpoint_static_world','').value)
  if checkpoint_world:
   from .laser_reference import static_visual_segments
   extra,provenance=static_visual_segments(checkpoint_world);combined=np.concatenate([s,extra]);self.checkpoint_map=(combined[:,0],combined[:,1]-combined[:,0],np.sum((combined[:,1]-combined[:,0])**2,axis=1));self.evidence('checkpoint_static_reference',{'world_file':checkpoint_world,'declared_static_visual_segments':len(extra),'provenance':provenance,'collision_geometry_changed':False,'dynamic_targets_excluded':True})
  if os.environ.get('MIE1075_R5_DOCK_PARAM_ISOLATION')=='1':
   self.add_post_set_parameters_callback(self.trace_pickup_parameter_commit)

 def trace_pickup_parameter_commit(self,parameters):
  for parameter in parameters:
   if parameter.name=='pickup_dock_pose':
    self.get_logger().info('R5_PICKUP_PARAMETER_SERVER '+json.dumps(
      {'event':'committed','source_ros_ns':self.get_clock().now().nanoseconds,
       'wall_monotonic_ns':time.monotonic_ns(),'pose_map':list(parameter.value)}))

 def receive_amcl_pose(self,message,info):
  with self.lock:
   self.checkpoint_measurements.append((message,time.monotonic(),bytes(info.get('publisher_gid') or ()).hex()))

 def receive_scan(self, message):
  if self.require_checkpoint_tf:
   with self.lock:
    self.checkpoint_scan_receipts.append((rclpy.time.Time.from_msg(message.header.stamp).nanoseconds,
                                          message.header.frame_id,self.get_clock().now().nanoseconds))
  if self.reliability_mode != 'off':
   stamp = rclpy.time.Time.from_msg(message.header.stamp).nanoseconds
   self.reliability_scan_receipts[stamp] = self.get_clock().now().nanoseconds
   while len(self.reliability_scan_receipts) > 32:
    self.reliability_scan_receipts.pop(next(iter(self.reliability_scan_receipts)))
  self.scans.append(message)

 def transit_reliability(self):
  from .localization_features import features

  if len(self.scans) < 3:
   raise ValueError('Transit monitor requires three LiDAR observations')
  scan = list(self.scans)[-3]
  stamp = rclpy.time.Time.from_msg(scan.header.stamp)
  current_age = (self.get_clock().now() - stamp).nanoseconds / 1e9
  if not -.02 <= current_age < .5:
   raise ValueError('Stale transit reliability observation')
  receipt = self.reliability_scan_receipts.get(stamp.nanoseconds)
  if receipt is None:
   raise ValueError('Transit scan receipt timestamp unavailable')
  begin = time.perf_counter()
  estimate = planar(self.lookup_transform('map','base_footprint',stamp))
  sensor = planar(self.lookup_transform('base_footprint',scan.header.frame_id,stamp))
  vector = features(scan.ranges,scan.angle_min,scan.angle_increment,sensor,estimate,
                    self.reliability_segments,(receipt-stamp.nanoseconds)/1e9,'TRANSIT')
  model_started=time.perf_counter()
  if self.reliability_mode=='svm':
   score=self.reliability_model.score(vector)
   accepted=score>=self.reliability_model.threshold
   model_sha=self.reliability_model.sha256
  else:
   score=None
   accepted=self.reliability_mode!='always' and vector['residual_median_m']<=.018 and vector['inlier_fraction']>=.85
   model_sha=None
  self.evidence('localization_reliability_decision',dict(
    schema='localization_reliability_v1',mode=self.reliability_mode,
    run_id=os.environ.get('MIE1075_RUN_ID'),scenario_id=os.environ.get('MIE1075_SCENARIO_ID'),
    trial_seed=os.environ.get('MIE1075_TRIAL_SEED'),
    model_sha256=model_sha,source_sim_s=stamp.nanoseconds/1e9,decision_age_sim_s=current_age,
    score=score,features=vector,frame_id=scan.header.frame_id,estimated_base_pose_map=estimate.tolist(),
    stage='empty_route_checkpoint',action='accept_regular_fit' if accepted else 'request_coarse_rescan',
    retry_budget=2,truth_used=False,model_ms=(time.perf_counter()-model_started)*1000.,
    decision_ms=(time.perf_counter()-begin)*1000.))
  return accepted

 def stop_docking(self,request,response):
  # Latching stop for this server instance; no untested half-mission resume.
  with self.command_lock:
   self.cancel_motion.set();self.cmd.publish(Twist())
  self.evidence('docking_stop_ack',{'no_further_nonzero_docking_commands':True,'truth_used':False})
  response.success=True;response.message='docking command latch stopped; fresh scene/server required to restart';return response
 def command(self,msg):
  with self.command_lock:
   if self.cancel_motion.is_set():
    self.cmd.publish(Twist())
    if any(abs(v)>0 for v in [msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z]):raise ValueError('DOCKING_STOP_REQUESTED')
    return
   self.cmd.publish(msg)
 def lookup_transform(self,target,source,stamp):
  started=time.monotonic();success=False
  try:
   result=self.buffer.lookup_transform(target,source,stamp,timeout=Duration(seconds=self.tf_wait_timeout));success=True;return result
  finally:
   if self.state_trace_enabled:self.state_trace.append({'kind':'tf_wait','wall':started,'elapsed_wall':time.monotonic()-started,'target':target,'source':source,'stamp_sim':stamp.nanoseconds*1e-9,'success':success,'timeout_wall_budget':self.tf_wait_timeout})
 def base_odometry(self,m):
  with self.lock:
   self.base_odom=m
   if self.initial_odom_checkpoint and self.start_odom_anchor is None:
    stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    p=m.pose.pose
    q=p.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    current=np.array([p.position.x,p.position.y,yaw])
    v=m.twist.twist
    if (0.<stamp<=5. and m.header.frame_id=='odom' and m.child_frame_id=='base_footprint'
        and np.all(np.isfinite(current)) and np.linalg.norm(current[:2])<=.015 and abs(yaw)<=.02
        and math.hypot(v.linear.x,v.linear.y)<.005 and abs(v.angular.z)<.01):
     self.start_odom_anchor=(stamp,current)

 def initial_checkpoint_reference(self):
  if (self.start_odom_anchor is None or self.declared_start_prior.shape!=(3,)
      or not np.all(np.isfinite(self.declared_start_prior))):
   raise ValueError('Missing measured startup odometry or explicitly declared prior')
  anchor_stamp,anchor=self.start_odom_anchor
  scan=list(self.scans)[-3]
  source=rclpy.time.Time.from_msg(scan.header.stamp)
  now=self.get_clock().now().nanoseconds*1e-9
  stamp=source.nanoseconds*1e-9
  if not (-.02<=now-stamp<.5 and 0.<stamp-anchor_stamp<=120.):
   raise ValueError('Startup odometry propagation exceeds the source-time window')
  measured=planar(self.lookup_transform('odom','base_footprint',source))
  reference=predict_odometry(self.declared_start_prior,anchor,measured)
  prior=planar(self.lookup_transform('map','base_footprint',source))
  waypoint=np.array([0.,2.5,0.])
  if (np.linalg.norm(prior[:2]-waypoint[:2])>.20 or np.linalg.norm(reference[:2]-waypoint[:2])>.65
      or abs(wrap(reference[2]-waypoint[2]))>.30 or np.linalg.norm(reference[:2]-prior[:2])>.75
      or not self.footprint_safe(reference)):
   raise ValueError('Propagated startup odometry violates first-checkpoint safety bounds')
  self.evidence('initial_checkpoint_odometry_reference',{
    'source_sim_s':stamp,'anchor_sim_s':anchor_stamp,'declared_prior':self.declared_start_prior.tolist(),
    'initial_odom':anchor.tolist(),'current_odom':measured.tolist(),'observed_amcl':prior.tolist(),
    'reference':reference.tolist(),'truth_used':False})
  return reference
 def wait_stationary_base(self,pickup):
  # Cold multi-start map registration compares scans from a stationary base.
  # Require >=.3 source seconds / >=8 laser samples after measured stopping.
  # At5mm/s and.01rad/s residual motion is <=1.5mm/.003rad per window,
  # well below existing25mm/.08rad local-fit bounds. Bounds are unchanged.
  started=time.monotonic();stable=None;anchor=None;records=[]
  while time.monotonic()-started<5.:
   self.command(Twist());self.hold_and_stow(require_hold=not pickup)
   with self.lock:msg=self.base_odom
   now=self.get_clock().now().nanoseconds*1e-9
   if msg is not None:
    stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;v=msg.twist.twist;linear=math.hypot(v.linear.x,v.linear.y);angular=abs(v.angular.z);p=msg.pose.pose;z=p.orientation;yaw=math.atan2(2*(z.w*z.z+z.x*z.y),1-2*(z.y*z.y+z.z*z.z));pose=np.array([p.position.x,p.position.y,yaw]);age=now-stamp
    valid=bool(np.all(np.isfinite(pose)) and math.isfinite(linear+angular) and -.02<=age<.25 and linear<.005 and angular<.01)
    if not valid:stable=None;anchor=None
    elif stable is None:stable=stamp;anchor=pose.copy()
    elif np.linalg.norm(pose[:2]-anchor[:2])>.001 or abs(wrap(pose[2]-anchor[2]))>.001:stable=stamp;anchor=pose.copy()
    scans=list(self.scans);batch_new=bool(stable is not None and len(scans)>=8 and scans[-8].header.stamp.sec+scans[-8].header.stamp.nanosec*1e-9>=stable)
    ready=False
    if stable is not None and stamp-stable>=.3 and batch_new:
     selected=rclpy.time.Time.from_msg(scans[-3].header.stamp)
     ready=self.buffer.can_transform('map','base_footprint',selected) and self.buffer.can_transform('odom','base_footprint',selected)
    records.append({'wall':time.monotonic(),'stamp_sim':stamp,'age_sim':age,'linear_m_s':linear,'angular_rad_s':angular,'stable_start_sim':stable,'batch_after_stop':batch_new,'exact_tf_ready':bool(ready)})
    if ready:
     self.evidence('precision_start_settle',{'passed':True,'elapsed_wall':time.monotonic()-started,'samples':records,'zero_velocity_only':True,'truth_used':False});return
   time.sleep(.02)
  self.evidence('precision_start_settle',{'passed':False,'elapsed_wall':time.monotonic()-started,'samples':records,'zero_velocity_only':True,'truth_used':False});raise ValueError('base did not provide fresh stationary odometry / post-stop laser / exact TF before registration')
 def contacts(self,m):
  left=right=False
  for c in m.contacts:
   names=c.collision1.name+' '+c.collision2.name
   if str(self.get_parameter('payload_contact_name').value) not in names or not c.positions:continue
   left=left or 'finger_left' in names;right=right or 'finger_right' in names
  with self.lock:self.both=left and right;self.latest_contact=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 def joint_state(self,m,info):
  callback=time.monotonic();stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  if not self.state_trace_enabled:
   with self.lock:
    for name,value in zip(m.name,m.position):
     if self.reject_regressive_joint_states and name in self.joints and stamp<self.joints[name][1]:continue
     self.joints[name]=(value,stamp)
   return
  with self.lock:
   self.state_counts['callbacks']+=1
   regressions={name:self.joints[name][1]-stamp for name in m.name if name in self.joints and self.joints[name][1]>stamp}
   self.state_counts['regressions']+=bool(regressions)
   meta={'callback_wall':callback,'cache_wall':time.monotonic(),'clock_sim':self.get_clock().now().nanoseconds*1e-9,'stamp_sim':stamp,'dds_source_unix_ns':info['source_timestamp'],'dds_received_unix_ns':info['received_timestamp'],'callback_unix_ns':time.time_ns(),'publisher_gid':list(info.get('publisher_gid',[])),'names':list(m.name),'regressions':regressions}
   for name,value in zip(m.name,m.position):
    if self.reject_regressive_joint_states and name in self.joints and stamp<self.joints[name][1]:continue
    self.joints[name]=(value,stamp);self.state_meta[name]=meta
   meta['cache_wall']=time.monotonic()
   if self.state_trace_enabled and (regressions or callback-self.state_trace_last>.1):self.state_trace.append({'kind':'callback',**meta});self.state_trace_last=callback
 def probe_freshness(self,request,response):
  start=time.monotonic();failures=[];fits=0;fit_errors={}
  while time.monotonic()-start<35:
   try:self.hold_and_stow(require_hold=False)
   except ValueError as e:failures.append(str(e))
   try:
    if self.scans:self.fit_scan(self.scans[-1]);fits+=1
   except Exception as e:fit_errors[str(e)]=fit_errors.get(str(e),0)+1
   time.sleep(.12)
  response.success=not failures and fits>0;response.message=json.dumps({'failures':failures,'fits':fits,'fit_errors':fit_errors,'scan_count':len(self.scans),'counts':self.state_counts})
  self.evidence('freshness_probe',{'wall_seconds':time.monotonic()-start,'failures':failures,'fits':fits,'fit_errors':fit_errors,'scan_count':len(self.scans),'counts':self.state_counts,'trace':list(self.state_trace)})
  return response
 def fit_scan(self,m,reference=None,validation_time=None,lock_position=False,verify_reference_mode=False,reference_near_range=False):
  stamp=rclpy.time.Time.from_msg(m.header.stamp);now=self.get_clock().now().nanoseconds*1e-9 if validation_time is None else validation_time;age=now-stamp.nanoseconds*1e-9
  if not -.02<=age<.5:raise ValueError(f'stale/future laser age {age:.6f}s')
  initial=planar(self.lookup_transform('map','base_footprint',stamp)) if reference is None else np.array(reference)
  laser=planar(self.lookup_transform('base_footprint',m.header.frame_id,stamp));ranges=np.array(m.ranges);angles=m.angle_min+np.arange(len(ranges))*m.angle_increment;indices=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3]
  if len(indices)<40:raise ValueError('insufficient laser points')
  local=transform(np.stack([ranges[indices]*np.cos(angles[indices]),ranges[indices]*np.sin(angles[indices])],axis=1),laser)
  def residual(q):
   points=transform(local,q);d=points[:,None,:]-self.starts[None,:,:];alpha=np.clip(np.sum(d*self.delta[None,:,:],axis=2)/self.lens,0,1);nearest=self.starts[None,:,:]+alpha[:,:,None]*self.delta[None,:,:];return np.sqrt(np.min(np.sum((points[:,None,:]-nearest)**2,axis=2),axis=1))
  analytic=None;fit_started=time.monotonic()
  if self.analytic_scan_jacobian:
   from .laser_geometry import ExactSegmentResidual
   analytic=ExactSegmentResidual(local,self.starts,self.delta,self.lens);residual=analytic.residual
  bounds=np.array([.3,.6,.3] if reference is None else [.025,.025,.08])
  if lock_position:
   fit=least_squares(lambda v:residual(np.array([initial[0],initial[1],v[0]])),[initial[2]],jac=(lambda v:analytic.jacobian(np.array([initial[0],initial[1],v[0]]))[:,2:3]) if analytic is not None else '2-point',bounds=([initial[2]-.08],[initial[2]+.08]),loss='soft_l1',f_scale=.025,max_nfev=80);q=np.array([initial[0],initial[1],fit.x[0]]);err=residual(q)
  else:
   best=None;visible_candidates=[];unsafe_visible=False;mode_audit=[]
   for dx,dy in ([(x,y) for x in [-.25,0,.25] for y in [-.4,-.2,0,.2,.4]] if reference is None else [(0,0)]):
    fit=least_squares(residual,initial+[dx,dy,0],jac=analytic.jacobian if analytic is not None else '2-point',bounds=(initial-bounds,initial+bounds),loss='soft_l1',f_scale=.025,max_nfev=80);err=residual(fit.x);score=float(np.mean(np.minimum(err,.2)**2))
    if self.validate_visible_initial_modes and reference is None:
     from .visible_laser_geometry import first_hit_consistency
     report=first_hit_consistency(local,self.starts,self.delta,fit.x,laser[:2]);original_ok=bool(np.median(err)<=.018 and np.mean(err<.03)>=.85 and np.all(np.abs(fit.x-initial)<=bounds*.98));safe=self.footprint_safe(fit.x)
     median=float(np.median(err));inliers=float(np.mean(err<.03))
     interior=bool(np.all(np.abs(fit.x-initial)<=bounds*.98))
     gates=(('residual',median<=.018),('inlier_fraction',inliers>=.85),
            ('trust_region',interior),('first_visible',report['passed']),('footprint',safe))
     mode_audit.append({'xy_seed_delta_m':[dx,dy],'pose':fit.x.tolist(),
       'median_error_m':median,'inlier_fraction':inliers,'gates':dict(gates),
       'first_rejection':next((name for name, passed in gates if not passed),None),'visible':report})
     if original_ok and report['passed'] and not safe:unsafe_visible=True
     if original_ok and report['passed'] and safe:visible_candidates.append((score,fit.x.copy(),err.copy(),report))
    if best is None or score<best[0]:best=(score,fit.x,err)
   if self.validate_visible_initial_modes and reference is None:
    def reject_cold(reason):
     failure=ValueError(reason)
     failure.fit_context={'mode_proposals':mode_audit,'map_T_base':initial.tolist(),
                          'base_T_scan':laser.tolist(),
                          'reference_sha256':self.reference_digest()}
     raise failure
    if unsafe_visible:reject_cold('physically unsafe first-visible laser map mode; collision not suppressed')
    if not visible_candidates:reject_cold('uncertain laser/map fit: no safe first-visible surface mode')
    chosen=min(visible_candidates,key=lambda x:x[0]);reference_q=chosen[1]
    if any(np.linalg.norm(x[1][:2]-reference_q[:2])>.025 or abs(wrap(x[1][2]-reference_q[2]))>.03 for x in visible_candidates):reject_cold('ambiguous first-visible laser map modes')
    best=chosen[:3];self.evidence('visible_initial_registration',{'prior':initial.tolist(),'selected':reference_q.tolist(),'visible_report':chosen[3],'candidate_count':len(visible_candidates),'truth_used':False})
   _,q,err=best
  if np.median(err)>.018 or np.mean(err<.03)<.85 or np.any(np.abs(q-initial)>bounds*.98):raise ValueError(f'uncertain laser/map fit median={np.median(err):.6f} inliers={np.mean(err<.03):.4f} displacement={(q-initial).tolist()}')
  visible=None
  if verify_reference_mode:
   from .visible_laser_geometry import first_hit_consistency
   visible=first_hit_consistency(local,self.starts,self.delta,q,laser[:2],
                                 float(m.range_min) if reference_near_range else 0.)
   if not visible['passed']:raise ValueError('checkpoint odometry seed disagrees with first-visible laser geometry')
   if not self.footprint_safe(q):raise ValueError('checkpoint odometry seed led to an unsafe laser fit')
  return q,{'registration_wall_seconds':time.monotonic()-fit_started,'analytic_jacobian':self.analytic_scan_jacobian,'residual_evaluations':analytic.evals if analytic is not None else None,'initial':initial.tolist(),'position_locked_to_short_term_odometry':lock_position,'fit':q.tolist(),'median_error':float(np.median(err)),'inlier_fraction':float(np.mean(err<.03)),'first_visible':visible}
 def reference_digest(self):
  import hashlib
  digest=hashlib.sha256()
  for array in (self.starts,self.delta,self.lens):
   digest.update(np.asarray(array,dtype='<f8').tobytes())
  return digest.hexdigest()
 def stationary_fit(self,reference=None,verify_reference_mode=False,reference_near_range=False):
  if reference is None:
   if len(self.scans)<3:raise ValueError('need laser for cold registration')
   # Global search is a prior, not the final observation. Refresh the batch
   # afterwards so neither TF history nor AMCL receives an old stamp.
   scan=list(self.scans)[-3]
   try:
    reference,_=self.fit_scan(scan)
   except (ValueError,TransformException) as failure:
    source=rclpy.time.Time.from_msg(scan.header.stamp)
    transforms={}
    for target, origin in (('odom','base_footprint'),('map','base_footprint'),
                           ('base_footprint',scan.header.frame_id)):
     try:transforms[f'{target}<-{origin}']=planar(self.lookup_transform(target,origin,source)).tolist()
     except TransformException as error:transforms[f'{target}<-{origin}']={'unavailable':str(error)}
    self.evidence('stationary_cold_scan_rejected',{
        'reason':str(failure),'scan_frame':scan.header.frame_id,
        'source_sim_s':rclpy.time.Time.from_msg(scan.header.stamp).nanoseconds/1e9,
        'angle_min':scan.angle_min,'angle_increment':scan.angle_increment,
        'range_min':scan.range_min,'range_max':scan.range_max,'source_time_planar_tf':transforms,
        'reference_sha256':self.reference_digest(),'fit_context':getattr(failure,'fit_context',{}),
        'ranges':[float(distance) if math.isfinite(distance) else None for distance in scan.ranges],
        'truth_used':False})
    raise
  scans=list(self.scans)[-8:-2:2]
  if len(scans)<3:raise ValueError('need three laser observations')
  captured=self.get_clock().now().nanoseconds*1e-9
  results=[self.fit_scan(m,reference=reference,validation_time=captured,verify_reference_mode=verify_reference_mode,reference_near_range=reference_near_range) for m in scans];values=np.array([r[0] for r in results])
  if np.max(np.ptp(values,axis=0))>.025:raise ValueError('base moving or inconsistent fit')
  return np.median(values,axis=0),[r[1] for r in results],scans[-1].header.stamp
 def publish_pose(self,q,stamp):
  msg=PoseWithCovarianceStamped();msg.header.frame_id='map';msg.header.stamp=stamp;msg.pose.pose.position.x=float(q[0]);msg.pose.pose.position.y=float(q[1]);msg.pose.pose.orientation.z=math.sin(q[2]/2);msg.pose.pose.orientation.w=math.cos(q[2]/2);msg.pose.covariance[0]=msg.pose.covariance[7]=msg.pose.covariance[35]=.0001;self.pub.publish(msg)
 def evidence(self,prefix,data):
  out=self.get_parameter('evidence_dir').value
  if out:
   folder=Path(out);folder.mkdir(parents=True,exist_ok=True);(folder/(prefix+'_'+str(time.monotonic_ns())+'.json')).write_text(json.dumps(data,indent=2)+'\n')
 def wait_for_checkpoint_tf(self,fit,fit_stamp,published_sim):
  from .checkpoint_confirmation import assess,CONFIRMATIONS
  fit_time=rclpy.time.Time.from_msg(fit_stamp)
  start_odom=planar(self.lookup_transform('odom','base_footprint',fit_time))
  deadline=time.monotonic()+9.
  publish_ns=round(published_sim*1e9)
  last_source=publish_ns
  consecutive=0
  observations=Counter()
  pending=None
  request_source=0
  next_request_wall=0.
  requests=0
  self.command(Twist())
  try:
   while time.monotonic()<deadline:
    now_wall=time.monotonic()
    if pending is not None and (pending.done() or now_wall>=request_deadline):
     if pending.done():
      outcome='acknowledged' if pending.exception() is None else 'request_error'
     else:
      self.amcl_updates.remove_pending_request(pending)
      pending.cancel()
      outcome='request_timeout'
     observations[outcome]+=1
     self.evidence('checkpoint_nomotion_update',dict(request_ros_ns=request_ros,
            request_scan_source_ns=request_source,elapsed_wall_s=now_wall-request_wall,outcome=outcome))
     pending=None
    with self.lock:
     updates=tuple(self.checkpoint_measurements)
     scans={source:(frame,received) for source,frame,received in self.checkpoint_scan_receipts}
     base_odom=self.base_odom
    latest_scan=self.scans[-1] if self.scans else None
    now_ns=self.get_clock().now().nanoseconds
    current_stamp=rclpy.time.Time.from_msg(latest_scan.header.stamp) if latest_scan is not None else None
    # The initial-pose publication starts the measurement epoch. A genuinely
    # new posterior can arrive between accepted no-motion service requests.
    candidates=[]
    for msg,receipt,gid in updates:
     stamp=rclpy.time.Time.from_msg(msg.header.stamp)
     if (msg.header.frame_id=='map' and last_source<stamp.nanoseconds
         and 0<=(now_ns-stamp.nanoseconds)/1e9<1.5 and stamp.nanoseconds in scans):
      candidates.append((stamp.nanoseconds,stamp,msg,receipt,gid))
    scan_fresh=current_stamp is not None and 0<=(now_ns-current_stamp.nanoseconds)/1e9<.5
    if candidates and scan_fresh and base_odom is not None:
     _,stamp,msg,receipt,gid=max(candidates,key=lambda row:row[0])
     if current_stamp.nanoseconds>=stamp.nanoseconds:
      try:
       odom=planar(self.lookup_transform('odom','base_footprint',stamp))
       current_odom=planar(self.lookup_transform('odom','base_footprint',current_stamp))
       effective=planar(self.lookup_transform('map','base_footprint',current_stamp))
       map_odom=self.lookup_transform('map','odom',current_stamp)
      except TransformException:
       observations['exact_source_tf_unavailable']+=1
      else:
       motion=base_odom.twist.twist
       stationary=(math.hypot(motion.linear.x,motion.linear.y)<.005 and abs(motion.angular.z)<.01
                   and -.02<=(now_ns-rclpy.time.Time.from_msg(base_odom.header.stamp).nanoseconds)/1e9<.25)
       pose=msg.pose.pose
       q=pose.orientation
       posterior=np.array([pose.position.x,pose.position.y,
                           math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
       expected=predict_odometry(fit,start_odom,odom)
       estimate=assess(expected,posterior,predict_odometry(effective,current_odom,odom),
                       [msg.pose.covariance[i] for i in (0,7,35)])
       last_source=stamp.nanoseconds
       if not stationary:
        estimate.update(accepted=False,confirmation_reason='not_stationary')
       consecutive=consecutive+1 if estimate['accepted'] else 0
       observations[estimate['confirmation_reason']]+=1
       scan=scans[last_source]
       result=dict(source_sim_s=last_source/1e9,posterior=posterior.tolist(),
                 fit_propagated=expected.tolist(),posterior_covariance=list(msg.pose.covariance),
                 fit_source_sim_s=fit_time.nanoseconds/1e9,fit_covariance_xyz_yaw=[.0001]*3,
                 scan_frame=scan[0],scan_received_ros_ns=scan[1],posterior_publisher_gid=gid,
                 posterior_publisher_count=self.count_publishers('/amcl_pose'),
                 posterior_received_monotonic_s=receipt,effective_source_sim_s=current_stamp.nanoseconds/1e9,
                 odom_at_measurement=odom.tolist(),odom_at_effective=current_odom.tolist(),
                 map_odom_at_effective=planar(map_odom).tolist(),effective_base_pose=effective.tolist(),
                 posterior_propagated=predict_odometry(posterior,odom,current_odom).tolist(),
                 fit_propagated_to_departure=predict_odometry(fit,start_odom,current_odom).tolist(),
                 stationary=stationary,consecutive_measurements=consecutive,
                 pending_nomotion_request=pending is not None,
                 passed=consecutive>=CONFIRMATIONS and pending is None,truth_used=False,**estimate)
       self.evidence('checkpoint_amcl_update',result)
       if result['passed']:
        self.evidence('checkpoint_amcl_confirmation',dict(fit_source_sim_s=fit_time.nanoseconds/1e9,
             outcome='passed',requests=requests,poll_and_measurement_counts=dict(observations)))
        return result
    else:
     observations['no_fresh_source_matched_posterior' if scan_fresh else 'no_fresh_scan']+=1
    # Limit forced updates using both wall time and a genuinely new scan.
    # Keep collecting measurements independently of acknowledgement timing.
    now_wall=time.monotonic()
    if (pending is None and scan_fresh and current_stamp.nanoseconds>request_source
        and now_wall>=next_request_wall and now_wall<deadline and requests<12
        and self.amcl_updates.service_is_ready()):
     self.command(Twist())
     request_source=current_stamp.nanoseconds
     request_ros=self.get_clock().now().nanoseconds
     request_wall=now_wall
     request_deadline=min(deadline,request_wall+2.5)
     next_request_wall=request_wall+.6
     pending=self.amcl_updates.call_async(Empty.Request())
     requests+=1
    time.sleep(.025)
   self.evidence('checkpoint_amcl_confirmation',dict(fit_source_sim_s=fit_time.nanoseconds/1e9,
        outcome='bounded_confirmation_timeout',requests=requests,poll_and_measurement_counts=dict(observations)))
   raise ValueError('recovery fit was not confirmed by consistent fresh AMCL measurements')
  finally:
   if pending is not None and not pending.done():
    self.amcl_updates.remove_pending_request(pending)
    pending.cancel()
 def checkpoint_proposal(self,westbound_return=False):
  from .checkpoint_geometry import propose_checkpoint
  m=list(self.scans)[-3];stamp=rclpy.time.Time.from_msg(m.header.stamp);age=self.get_clock().now().nanoseconds*1e-9-stamp.nanoseconds*1e-9
  if not -.02<=age<.5:raise ValueError('checkpoint proposal stale laser')
  prior=planar(self.lookup_transform('map','base_footprint',stamp));laser=planar(self.lookup_transform('base_footprint',m.header.frame_id,stamp));ranges=np.array(m.ranges);angles=m.angle_min+np.arange(len(ranges))*m.angle_increment;idx=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3]
  if len(idx)<40:raise ValueError('checkpoint proposal insufficient laser')
  local=transform(np.c_[ranges[idx]*np.cos(angles[idx]),ranges[idx]*np.sin(angles[idx])],laser);known=(np.array([2.5,2.5,math.pi]) if westbound_return else min([np.array([0.,2.5,0.]),np.array([2.5,2.5,0.])],key=lambda q:np.linalg.norm(q[:2]-prior[:2])));q,report=propose_checkpoint(local,self.starts,self.delta,self.lens,prior,known,self.footprint_safe,laser[:2],yaw_seed_offsets=(0.,-.15,.15) if self.checkpoint_map is not None else (0.,),westbound_return=westbound_return);self.evidence('checkpoint_coarse_proposal',{'prior':prior.tolist(),'known_checkpoint':known.tolist(),'scan_stamp_sim':stamp.nanoseconds*1e-9,'report':report,'truth_used':False});return q
 def route_checkpoint_reference(self,anchor,coarse_candidates):
  anchor_pose,anchor_odom,anchor_source=anchor
  scan=list(self.scans)[-3]
  source=rclpy.time.Time.from_msg(scan.header.stamp)
  source_sim=source.nanoseconds/1e9
  if not -.02<=self.get_clock().now().nanoseconds/1e9-source_sim<.5:
   raise ValueError('route anchor requires fresh exact-source scan')
  if not 0.<source_sim-anchor_source<=90.:
   raise ValueError('confirmed route anchor expired')
  odom=planar(self.lookup_transform('odom','base_footprint',source))
  displacement=float(np.linalg.norm(odom[:2]-anchor_odom[:2]))
  prediction=predict_odometry(anchor_pose,anchor_odom,odom)
  # The fallback is only for the established second eastbound checkpoint.
  if (displacement>3. or np.linalg.norm(prediction[:2]-[2.5,2.5])>.65
      or abs(wrap(prediction[2]))>.30 or not self.footprint_safe(prediction)):
   raise ValueError('route anchor lies outside the checked arrival region')
  usable=[r for r in coarse_candidates if r.get('quality') and r.get('original_trust_region_interior')
          and r.get('known_region') and r.get('footprint_safe')
          and r.get('first_hit_consistency',{}).get('passed')]
  if not usable:
   raise ValueError('route anchor lacks an independent geometric proposal')
  # Use the original ambiguity distances on the current candidates.
  if any(np.linalg.norm(np.asarray(r['pose'])[:2]-prediction[:2])>.025
         or abs(wrap(r['pose'][2]-prediction[2]))>.03 for r in usable):
   raise ValueError('route anchor conflicts with a safe current geometric proposal')
  self.evidence('r6_route_checkpoint_anchor',{
   'confirmed_fit_source_sim_s':anchor_source,'new_scan_source_sim_s':source_sim,
   'odom_displacement_m':displacement,'seed':prediction.tolist(),
   'coarse_agreeing_proposals':len(usable),'truth_used':False})
  return prediction,usable

 def correct_checkpoint(self,request,response,westbound_return=False):
  # Compare monitor triggers under the same regular/coarse fit budget.
  original_map=(self.starts,self.delta,self.lens)
  attempts=[]
  first_route=self.first_route_checkpoint and not westbound_return
  self.first_route_checkpoint=False
  if not westbound_return:
   self.eastbound_checkpoint_count+=1
  later_anchor=(self.route_anchor if self.route_anchor_enabled and not westbound_return
                and self.eastbound_checkpoint_count==2 else None)
  self.route_anchor=None
  use_start_odom=False
  later_candidates=None
  if self.checkpoint_map is not None:self.starts,self.delta,self.lens=self.checkpoint_map
  self.pickup_route_anchor=None
  try:
   self.hold_and_stow(require_hold=False)
   with self.lock:values=[self.joints['ur5e_'+name+'_joint'][0] for name in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
   if not all(abs(wrap(v-q))<.1 for v,q in zip(values,[0,-1.5708,1.5708,0,0,0])):raise ValueError('route checkpoint requires measured stowed arm')
   self.wait_stationary_base(pickup=True)
   self.reference=None
   coarse_first=self.reliability_mode!='off' and not self.transit_reliability()
   for coarse in (coarse_first,not coarse_first):
    self.wait_stationary_base(pickup=True)
    scan_stamp=rclpy.time.Time.from_msg(list(self.scans)[-3].header.stamp).nanoseconds/1e9
    trace={'method':'coarse' if coarse else 'regular','start_scan_sim_s':scan_stamp}
    attempts.append(trace)
    try:
     startup_reference=None
     if not coarse and use_start_odom:
      try:
       startup_reference=self.initial_checkpoint_reference()
       trace['method']='startup_odometry_seeded_stationary'
      except (ValueError,TransformException) as unusable:
       trace['startup_reference_rejected']=str(unusable)
     route_reference=None
     if later_anchor is not None and later_candidates is not None and not coarse:
      try:
       route_reference=self.route_checkpoint_reference(later_anchor,later_candidates)
       trace['method']='confirmed_route_odometry_seeded_stationary'
      except (ValueError,TransformException) as unusable:
       trace['route_reference_rejected']=str(unusable)
     if route_reference is not None:
      seed,corroborating=route_reference
      q,records,stamp=self.stationary_fit(seed,verify_reference_mode=True)
      if (any(r['median_error']>.012 or r['inlier_fraction']<.95 for r in records)
          or any(np.linalg.norm(np.asarray(r['pose'])[:2]-q[:2])>.025
                 or abs(wrap(r['pose'][2]-q[2]))>.03 for r in corroborating)):
       raise ValueError('route anchor failed strict geometry or proposal agreement')
      self.evidence('r6_route_checkpoint_anchor_verified',{
       'observations':records,'source_sim_s':stamp.sec+stamp.nanosec/1e9,
       'fit':q.tolist(),'truth_used':False})
     elif startup_reference is not None:
      q,records,stamp=self.stationary_fit(startup_reference,verify_reference_mode=True)
     else:
      proposal=self.checkpoint_proposal(westbound_return) if coarse else None
      q,records,stamp=self.stationary_fit(proposal)
    except ValueError as error:
     trace.update(outcome='rejected',reason=str(error))
     if hasattr(error,'candidates'):
      self.evidence('checkpoint_proposal_rejected',{'reason':str(error),'candidates':error.candidates,'truth_used':False})
     # A common bounded second method is only eligible for uncertainty.
     # Unsafe, ambiguous, stale or mechanically invalid conditions terminate.
     candidates=getattr(error,'candidates',[])
     unsafe=any(r.get('quality') and r.get('original_trust_region_interior')
                and r.get('known_region') and r.get('first_hit_consistency',{}).get('passed')
                and not r.get('footprint_safe') for r in candidates)
     eligible=('uncertain laser/map fit' in str(error) or
               str(error)=='checkpoint insufficient corroborating safe fit proposals')
     if len(attempts)==2 or unsafe or not eligible:raise
     if (coarse and later_anchor is not None and self.checkpoint_map is not None
         and str(error)=='checkpoint insufficient corroborating safe fit proposals'):
      later_candidates=candidates
     use_start_odom=(first_route and self.initial_odom_checkpoint and coarse
       and self.start_odom_anchor is not None and self.checkpoint_map is not None
       and str(error)=='checkpoint insufficient corroborating safe fit proposals'
       and any(r.get('quality') and r.get('known_region') and r.get('footprint_safe')
               and r.get('first_hit_consistency',{}).get('passed') for r in candidates))
     continue
    source_sim_s=stamp.sec+stamp.nanosec/1e9
    trace.update(outcome='strict_fit_accepted',source_sim_s=source_sim_s,pose=q.tolist())
    self.reference=q.copy()
    published_sim=self.get_clock().now().nanoseconds/1e9
    self.publish_pose(q,stamp)
    self.evidence('laser_correction',{'observations':records,'published':q.tolist(),
                  'published_scan_sim_s':source_sim_s,'publish_call_sim_s':published_sim,
                  'coarse_checkpoint_proposal_used':coarse,'truth_used':False})
    if self.require_checkpoint_tf:
     try:
      trace['amcl_confirmation']=self.wait_for_checkpoint_tf(q,stamp,published_sim)
     except (ValueError,TransformException) as error:
      trace.update(outcome='amcl_handoff_rejected',reason=str(error))
      self.reference=None
      if len(attempts)<2:continue
      raise
    if self.require_checkpoint_tf and self.route_anchor_enabled and first_route:
     source=rclpy.time.Time.from_msg(stamp)
     self.route_anchor=(q.copy(),planar(self.lookup_transform('odom','base_footprint',source)),source_sim_s)
    if self.pickup_checkpoint_odom_seed:
     odom=planar(self.lookup_transform('odom','base_footprint',rclpy.time.Time.from_msg(stamp)))
     self.pickup_route_anchor=(q.copy(),odom,source_sim_s)
    self.evidence('localization_reliability_recovery',{'source_sim_s':source_sim_s,'outcome':'strict_fit_accepted',
                  'observations':records,'attempts':len(attempts),'methods':attempts,'truth_used':False})
    response.success=True
    response.message='Stationary three-scan route checkpoint measurement verified'
    break
  except Exception as error:
   self.evidence('localization_reliability_recovery',{'outcome':'rejected','reason':str(error),
                 'attempts':len(attempts),'methods':attempts,'truth_used':False})
   response.success=False
   response.message=str(error)
   self.get_logger().error('Route checkpoint rejected: '+str(error))
  finally:self.starts,self.delta,self.lens=original_map
  return response
 def observe_loaded_odometry(self):
  with self.lock:message=self.base_odom
  if message is None:raise ValueError('counter reobservation has no odometry')
  stamp=rclpy.time.Time.from_msg(message.header.stamp)
  age=self.get_clock().now().nanoseconds*1e-9-stamp.nanoseconds*1e-9
  if not -.02<=age<.25:raise ValueError('counter reobservation has stale odometry')
  p=message.pose.pose;q=p.orientation
  yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  return np.array([p.position.x,p.position.y,yaw])
 def turn_for_counter_observation(self,scan,laser,source_stamp,candidates,anchor):
  from .ambiguity_view import choose_view,displaced,plausible_modes
  modes=plausible_modes(candidates)
  angles=scan.angle_min+np.arange(0,len(scan.ranges),3)*scan.angle_increment
  choice,options=choose_view(modes,self.starts,self.delta,laser,angles,self.footprint_safe)
  self.evidence('counter_informative_view_choice',{'source_sim_s':source_stamp,'modes':modes.tolist(),
                'actions':options,'selected':choice,'truth_used':False})
  if choice is None:raise ValueError('no safe informative counter observation change')
  commanded=choice['angle_rad'];direction=math.copysign(1.,commanded)
  deadline=time.monotonic()+8.
  while time.monotonic()<deadline:
   self.hold_and_stow(require_hold=True)
   odom=self.observe_loaded_odometry()
   rotation=wrap(odom[2]-anchor[2])
   if np.linalg.norm(odom[:2]-anchor[:2])>.015 or abs(rotation)>.17:
    raise ValueError('counter reobservation motion outside the odometry bound')
   remaining=direction*(commanded-rotation)
   if remaining<=.009:
    self.command(Twist())
    self.evidence('counter_informative_view_completed',{'from_source_sim_s':source_stamp,
                  'odometry_rotation_rad':rotation,'requested_rad':commanded,'truth_used':False})
    return modes,anchor
   cmd=Twist();cmd.angular.z=direction*min(.10,max(.035,.9*remaining))
   for mode in modes:
    pose=predict_odometry(mode,anchor,odom)
    if any(not self.footprint_safe(displaced(pose,0.,cmd.angular.z*dt)) for dt in np.linspace(0.,.6,7)):
     raise ValueError('counter reobservation swept footprint rejected')
   self.command(cmd)
   time.sleep(.18)
   self.command(Twist())
   time.sleep(.04)
  raise ValueError('counter informative reobservation exceeded its wall budget')
 def refine_counter_range_proposal(self, scan, modes, initial_odom):
  from .counter_proposal_retry import coherent
  from .stationary_range_refinement import refine_stationary_ranges
  self.hold_and_stow(require_hold=True)
  self.wait_stationary_base(False)
  initial_stamp=rclpy.time.Time.from_msg(scan.header.stamp)
  captures=[scan]
  now=self.get_clock().now().nanoseconds/1e9
  for recent in list(self.scans)[-8:-2:2]:
   stamp=rclpy.time.Time.from_msg(recent.header.stamp)
   if stamp>initial_stamp and 0.<=now-stamp.nanoseconds/1e9<.5:
    captures.append(recent)
  if len(captures)<3:
   raise ValueError('range refinement needs the first observation and two distinct fresh scans')
  observations=[]
  for entry in captures:
   stamp=rclpy.time.Time.from_msg(entry.header.stamp)
   odom=planar(self.lookup_transform('odom','base_footprint',stamp))
   if np.linalg.norm(odom[:2]-initial_odom[:2])>.015 or abs(wrap(odom[2]-initial_odom[2]))>.02:
    raise ValueError('range refinement requires corroborating stationary odometry')
   lidar=planar(self.lookup_transform('base_footprint',entry.header.frame_id,stamp))
   ranges=np.asarray(entry.ranges)
   angles=entry.angle_min+np.arange(len(ranges))*entry.angle_increment
   indices=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3]
   if len(indices)<40:
    raise ValueError('range refinement scan has insufficient usable beams')
   local=transform(np.c_[ranges[indices]*np.cos(angles[indices]),ranges[indices]*np.sin(angles[indices])],lidar)
   observations.append(dict(points=local,laser_origin=lidar[:2],odom=odom,source_sim_s=stamp.nanoseconds/1e9))
  q,record=refine_stationary_ranges(observations,initial_odom,modes,self.starts,self.delta,self.lens,self.footprint_safe)
  self.evidence('counter_first_visible_range_refinement',dict(record,truth_used=False))
  if q is None:
   raise ValueError(record['reason'])
  self.hold_and_stow(require_hold=True)
  self.wait_stationary_base(False)
  confirm_seed=predict_odometry(q,initial_odom,self.observe_loaded_odometry())
  verified,results,stamp=self.stationary_fit(confirm_seed,verify_reference_mode=True)
  exact_odom=planar(self.lookup_transform('odom','base_footprint',rclpy.time.Time.from_msg(stamp)))
  expected=predict_odometry(q,initial_odom,exact_odom)
  if stamp.sec+stamp.nanosec/1e9<=observations[-1]['source_sim_s'] or not coherent(verified,expected):
   raise ValueError('range refinement failed independent fresh three-scan agreement')
  if not self.footprint_safe(verified):
   raise ValueError('range refinement verified footprint is unsafe')
  self.hold_and_stow(require_hold=True)
  self.evidence('counter_first_visible_range_verified',dict(pose=verified.tolist(),observations=results,
                source_sim_s=stamp.sec+stamp.nanosec/1e9,truth_used=False))
  return verified,results,stamp
 def continuous_scan_proposal(self):
  # Reuse the unchanged strict RC4 known-map proposal and fresh local gates.
  # This returns a sensor estimate. It neither moves the base nor publishes TF.
  self.hold_and_stow(require_hold=True);self.wait_stationary_base(False)
  from .checkpoint_geometry import propose_checkpoint
  from .counter_proposal_retry import coherent,weak_reference,verify_new_observation
  weak=None;weak_stamp=None;weak_odom=None;rotated=None
  for attempt in range(self.counter_observation_attempts):
   self.hold_and_stow(require_hold=True);self.wait_stationary_base(False)
   m=list(self.scans)[-3];stamp=rclpy.time.Time.from_msg(m.header.stamp);source_stamp=stamp.nanoseconds*1e-9;now=self.get_clock().now().nanoseconds*1e-9
   if not -.02<=now-source_stamp<.5:raise ValueError('counter proposal stale laser')
   # Snapshot the source epoch before the multi-start solve. Its compute
   # time can exceed the TF buffer, even while the base stays stopped.
   source_odom=planar(self.lookup_transform('odom','base_footprint',stamp))
   if weak is not None:
    if source_stamp <= weak_stamp:
     raise ValueError('counter retry did not acquire a new source scan')
    observed_odom=source_odom
    if np.linalg.norm(observed_odom[:2]-weak_odom[:2])>.002 or abs(wrap(observed_odom[2]-weak_odom[2]))>.003:
     raise ValueError('counter retry moved outside stationary acquisition bounds')
   prior=planar(self.lookup_transform('map','base_footprint',stamp));laser=planar(self.lookup_transform('base_footprint',m.header.frame_id,stamp));ranges=np.array(m.ranges);angles=m.angle_min+np.arange(len(ranges))*m.angle_increment;indices=np.flatnonzero(np.isfinite(ranges)&(ranges>.26)&(ranges<6.))[::3]
   if len(indices)<40:raise ValueError('counter proposal insufficient laser')
   local=transform(np.c_[ranges[indices]*np.cos(angles[indices]),ranges[indices]*np.sin(angles[indices])],laser);known=np.asarray(self.get_parameter('delivery_dock_pose').value,float)
   try:proposal,report=propose_checkpoint(local,self.starts,self.delta,self.lens,prior,known,self.footprint_safe,laser[:2],yaw_seed_offsets=(0.,-.15,.15))
   except Exception as e:
    self.evidence('counter_coarse_rejected',{'attempt':attempt+1,'scan_stamp_sim':source_stamp,'reason':str(e),'candidates':getattr(e,'candidates',[]),'truth_used':False})
    if attempt+1>=self.counter_observation_attempts:raise
    if self.informative_counter_reobserve and str(e)=='checkpoint ambiguous distinct map-fit solutions':
     from .ambiguity_view import plausible_modes
     try:return self.refine_counter_range_proposal(m,plausible_modes(e.candidates),source_odom)
     except (ValueError,TransformException) as refinement_error:
      self.evidence('counter_first_visible_range_rejected',dict(reason=str(refinement_error),
                    original_scan_source_sim_s=source_stamp,truth_used=False))
     modes,anchor=self.turn_for_counter_observation(m,laser,source_stamp,e.candidates,source_odom)
     rotated=(modes,anchor,source_stamp)
     continue
    weak=weak_reference(e);weak_stamp=source_stamp
    weak_odom=source_odom
    self.evidence('counter_fresh_observation_requested',{'weak_reference_NOT_published':weak.tolist(),'source_stamp_sim':source_stamp,'maximum_observations':self.counter_observation_attempts,'truth_used':False})
    continue
   if weak is not None:
    verify_new_observation(predict_odometry(weak,weak_odom,observed_odom),weak_stamp,proposal,source_stamp)
   if rotated is not None:
    modes,anchor,prior_stamp=rotated
    if not prior_stamp<source_stamp<=prior_stamp+15.:
     raise ValueError('counter reobservation source time outside original bound')
    latest=source_odom
    if not any(coherent(predict_odometry(mode,anchor,latest),proposal) for mode in modes):
     raise ValueError('counter view disagrees with every propagated admissible mode')
   report.update(observation_attempts=attempt+1,scan_stamp_sim=source_stamp,earlier_weak_reference=None if weak is None else weak.tolist(),weak_source_stamp_sim=weak_stamp,informative_turn_executed=rotated is not None)
   break
  self.evidence('counter_coarse_proposal',{'prior':prior.tolist(),'known_docking_goal':known.tolist(),'report':report,'truth_used':False,'policy':'unchanged strict proposal plus fresh3scan verification; no motion/no AMCL reset'})
  self.hold_and_stow(require_hold=True);self.wait_stationary_base(False);q,records,stamp=self.stationary_fit(proposal)
  if not self.footprint_safe(q):raise ValueError('counter correction footprint unsafe')
  self.hold_and_stow(require_hold=True);return q,records,stamp
 def correct_continuous_delivery(self,request,response):
  original_map=(self.starts,self.delta,self.lens)
  try:
   if not self.get_parameter('continuous_mode').value or self.checkpoint_map is None:raise ValueError('continuous counter mode/reference unavailable')
   self.starts,self.delta,self.lens=self.checkpoint_map;q,records,stamp=self.continuous_scan_proposal();self.publish_pose(q,stamp);self.reference=q.copy();self.evidence('laser_correction',{'published':q.tolist(),'observations':records,'counter_only':True,'truth_used':False});response.success=True;response.message='Stationary measured correction'
  except Exception as e:response.success=False;response.message=str(e)
  finally:self.starts,self.delta,self.lens=original_map;self.command(Twist())
  return response
 def correct(self,request,response):
  try:
   q,records,stamp=self.stationary_fit(self.reference);self.reference=q.copy();self.publish_pose(q,stamp);self.evidence('laser_correction',{'observations':records,'published':q.tolist(),'truth_used':False,'state_trace':list(self.state_trace) if self.state_trace_enabled else [],'state_counts':dict(self.state_counts) if self.state_trace_enabled else {},'trace_enabled':self.state_trace_enabled});self.get_logger().info('Stage3 laser AMCL correction '+str(q.tolist()));response.success=True;response.message='Stationary three-scan physical-map fit published to AMCL'
  except Exception as e:response.success=False;response.message=str(e);self.get_logger().error('Stage3 docking rejected: '+str(e))
  return response
 def footprint_safe(self,q):
  # SAT rectangle/box test, conservative navigation footprint plus 1 cm padding.
  c,s=math.cos(q[2]),math.sin(q[2]);axes=[np.array([1.,0]),np.array([0.,1]),np.array([c,s]),np.array([-s,c])];front=.542646 if self.get_parameter('include_base_front_offset').value else .505;corners=transform(np.array([[front,.36],[front,-.36],[-.505,-.36],[-.505,.36]]),q)
  for b in self.boxes:
   if b['model']=='ground_plane' or b['id']=='kitchen_floor':continue
   x,y,_=b['center'];sx,sy,_=b['size'];other=np.array([[x-sx/2,y-sy/2],[x-sx/2,y+sy/2],[x+sx/2,y-sy/2],[x+sx/2,y+sy/2]])
   if all(not (np.max(corners@axis)<np.min(other@axis) or np.max(other@axis)<np.min(corners@axis)) for axis in axes):return False
  return True
 def hold_and_stow(self,require_hold=True):
  if self.cancel_motion.is_set():raise ValueError('DOCKING_STOP_REQUESTED')
  now=self.get_clock().now().nanoseconds*1e-9
  with self.lock:
   if require_hold and (not self.both or not -.02<now-self.latest_contact<.5):raise ValueError('lost fresh bilateral finger contact')
   if self.state_trace_enabled:self.state_trace.append({'kind':'check','check_wall':time.monotonic(),'clock_sim':now,'joints':{k:{'value':v,'stamp_sim':st,'age_sim':now-st,'meta':self.state_meta.get(k)} for k,(v,st) in self.joints.items() if k.startswith('ur5e_')}})
   values=[]
   for name in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']:
    value,stamp=self.joints.get('ur5e_'+name+'_joint',(float('nan'),-1))
    if not math.isfinite(value) or now-stamp>.5:
     if self.state_trace_enabled:self.evidence('freshness_failure',{'joint':name,'age_sim':now-stamp,'trace':list(self.state_trace),'counts':self.state_counts})
     raise ValueError('arm state not fresh')
    values.append(value)
   original=[0,-1.5708,1.5708,0,0,0];legacy=original.copy();legacy[-1]=float(self.get_parameter('transport_wrist3').value);transport=list(self.get_parameter('transport_joints').value)
   if len(transport)!=6 or not any(all(abs(wrap(v-target))<.1 for v,target in zip(values,pose)) for pose in [original,legacy,transport]):raise ValueError('arm not in a checked transport configuration')
 def pickup_route_seed(self,goal):
  # Propagate a recent accepted route laser fit only to initialize the next fit.
  # A fresh stationary laser batch must still pass normal local tolerances,
  # first-visible consistency and footprint checks before any motion.
  if self.pickup_route_anchor is None:raise ValueError('no checked route checkpoint for pickup reobservation')
  anchor,original_odom,anchor_time=self.pickup_route_anchor
  self.hold_and_stow(require_hold=False)
  self.wait_stationary_base(pickup=True)
  source=rclpy.time.Time.from_msg(list(self.scans)[-3].header.stamp)
  source_time=source.nanoseconds/1e9
  age=source_time-anchor_time
  if not 0.<age<=90.:raise ValueError('route checkpoint outside odometry propagation age')
  current=planar(self.lookup_transform('odom','base_footprint',source))
  displacement=float(np.linalg.norm(current[:2]-original_odom[:2]))
  if displacement>3.:raise ValueError('route checkpoint outside odometry propagation distance')
  predicted=predict_odometry(anchor,original_odom,current)
  if np.linalg.norm(predicted[:2]-goal[:2])>.65 or not self.footprint_safe(predicted):
   raise ValueError('checkpoint odometry seed outside safe pickup region')
  self.evidence('pickup_route_odom_seed',{'anchor_stamp_sim_s':anchor_time,'source_stamp_sim_s':source_time,
                'odom_displacement_m':displacement,'prediction':predicted.tolist(),'truth_used':False})
  return predicted
 def alternate_pickup_scan(self,scan,prediction,phase):
  # An outlying point can be a correct return from a declared static visual
  # surface missing in the coarse collision-box map. Switch once per redock
  # only after independently corroborating the current position-locked fit.
  lock_position=phase!='straight'
  using_visual=self.checkpoint_map is not None and self.starts is self.checkpoint_map[0]
  near_range=os.environ.get('MIE1075_R5_LASER_NEAR_RANGE')=='1'
  try:
   return self.fit_scan(scan,prediction,lock_position=lock_position,
                        verify_reference_mode=using_visual,reference_near_range=near_range)
  except ValueError as error:
   if not(lock_position and self.checkpoint_map is not None and
          not using_visual and str(error).startswith('uncertain laser/map fit')):
    raise
   box_geometry=(self.starts,self.delta,self.lens)
   try:
    self.starts,self.delta,self.lens=self.checkpoint_map
    fitted,report=self.fit_scan(scan,prediction,lock_position=True,verify_reference_mode=True,reference_near_range=near_range)
   except (ValueError,TransformException):
    self.starts,self.delta,self.lens=box_geometry
    raise
   source=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
   self.evidence('pickup_redock_visual_reference',{'source_sim_s':source,'phase':phase,
                 'original_reason':str(error),'verified_static_visual_fit':report,'truth_used':False})
   return fitted,report
 @staticmethod
 def registered_docking_phase(pose, goal, outer, direction):
  """Choose a motion phase from the current registered planar control pose."""
  if direction*(pose[1]-outer[1])<=-.025:
   return 'outer'
  # A redock may begin in front of its new goal. The checked reverse segment
  # returns to the existing approach line before applying the straight gate.
  if direction*(goal[1]-pose[1])<-.015:
   return 'back_out'
  aligned=abs(pose[0]-goal[0])<.010 and abs(wrap(pose[2]-goal[2]))<.05
  return 'straight' if aligned else 'back_out'
 def precise(self,request,response,pickup=False):
  log=[];start=time.monotonic();q=None;final_scan_sim=None;final_estimate=None;phase='outer';goal=np.array([4.5,3.18,math.pi/2] if pickup else [4.5,float(self.get_parameter('delivery_dock_y').value),-math.pi/2])
  override=list(self.get_parameter('delivery_dock_pose').value) if not pickup and self.get_parameter('continuous_mode').value else []
  if pickup:
   pickup_override=list(self.get_parameter('pickup_dock_pose').value)
   if any(pickup_override):override=pickup_override
  if override:
   if len(override)!=3 or not np.all(np.isfinite(override)):raise ValueError('invalid explicit dock')
   goal=np.asarray(override,dtype=float)
  if pickup and not override:self.pickup_anchor=None
  goal_world=goal.copy();angle=((math.pi/2 if pickup else -math.pi/2)-goal[2]) if override else 0.;c,s=math.cos(angle),math.sin(angle);rotation=np.array([[c,-s],[s,c]])
  def control(p):return np.r_[rotation@p[:2],wrap(p[2]+angle)]
  goal=control(goal);original_map=(self.starts,self.delta,self.lens)
  guide_alt_pickup=bool(pickup and override and os.environ.get('MIE1075_R5_REDOCK_LATERAL_GUIDANCE')=='1')
  if override and not pickup and self.get_parameter('continuous_visual_reference').value:
   if self.checkpoint_map is None:raise ValueError('missing declared static visual reference')
   self.starts,self.delta,self.lens=self.checkpoint_map
  direction=1 if pickup else -1;outer=goal.copy();outer[1]-=direction*.20;last_stamp=None;quiet=0;recoveries=0;tf_misses=0
  try:
   self.hold_and_stow(require_hold=not pickup)
   if self.require_stationary_start:self.wait_stationary_base(pickup)
   self.reference=None
   try:
    if self.force_counter_proposal and not pickup:raise ValueError('uncertain laser/map fit: explicit focused-test proposal coverage')
    seed=None
    if pickup and override and self.pickup_anchor is not None:
     prior_pose,prior_odom,prior_stamp=self.pickup_anchor
     scan=list(self.scans)[-3]
     source=rclpy.time.Time.from_msg(scan.header.stamp)
     if not 0. < (source-rclpy.time.Time.from_msg(prior_stamp)).nanoseconds/1e9 < 120.:
      raise ValueError("checked pickup anchor expired")
     current_odom=planar(self.lookup_transform('odom','base_footprint',source))
     if np.linalg.norm(current_odom[:2]-prior_odom[:2])>.03 or abs(wrap(current_odom[2]-prior_odom[2]))>.04:
      raise ValueError("base moved since checked pickup observation")
     seed=predict_odometry(prior_pose,prior_odom,current_odom)
     if not self.footprint_safe(seed):raise ValueError("unsafe pickup anchor prediction")
     self.evidence('pickup_anchor_reuse',{'source_stamp_sim_s':source.nanoseconds/1e9,'prediction':seed.tolist(),'truth_used':False})
    q,records,initial_stamp=self.stationary_fit(seed)
   except ValueError as error:
    if pickup:
     if not self.pickup_checkpoint_odom_seed or override or not str(error).startswith('uncertain laser/map fit'):raise
     self.evidence('pickup_cold_fit_rejected',{'reason':str(error),'truth_used':False})
     predicted=self.pickup_route_seed(goal_world)
     try:
      q,records,initial_stamp=self.stationary_fit(predicted,verify_reference_mode=True)
     except (ValueError,TransformException) as original_seed_error:
      if (self.checkpoint_map is None or
          not str(original_seed_error).startswith(('uncertain laser/map fit','checkpoint odometry seed disagrees'))):
       raise
      # A prior supplies only a local search region. The alternate declared
      # static visual reference still needs three fresh first-visible fits,
      # the original trust window, and full-footprint checks before motion.
      self.starts,self.delta,self.lens=self.checkpoint_map
      self.wait_stationary_base(True)
      q,records,initial_stamp=self.stationary_fit(
       self.pickup_route_seed(goal_world),verify_reference_mode=True,
       reference_near_range=os.environ.get('MIE1075_R5_LASER_NEAR_RANGE')=='1')
      self.evidence('pickup_route_visual_reference',{'original_reason':str(original_seed_error),
                    'verified_pose':q.tolist(),'truth_used':False})
     self.evidence('pickup_route_odom_seed_verified',{'pose':q.tolist(),'stationary_observations':records,
                   'source_stamp_sim_s':initial_stamp.sec+initial_stamp.nanosec/1e9,'truth_used':False})
    else:
     if not override:raise
     self.evidence('continuous_cold_fit_rejected',{'reason':str(error),'truth_used':False})
     q,records,initial_stamp=self.continuous_scan_proposal()
   odom_previous=planar(self.lookup_transform('odom','base_footprint',rclpy.time.Time.from_msg(initial_stamp)));last_stamp=initial_stamp.sec+initial_stamp.nanosec*1e-9
   cq=control(q)
   if np.linalg.norm(q[:2]-goal_world[:2])>.65:raise ValueError('outside bounded final docking region')
   phase=self.registered_docking_phase(cq,goal,outer,direction)
   self.evidence('precision_phase_start',{'phase':phase,'source_sim_s':last_stamp,
      'longitudinal_remaining_m':direction*(goal[1]-cq[1]),'pose':q.tolist(),'goal':goal_world.tolist(),
      'truth_used':False})
   while time.monotonic()-start<180:
    self.command(Twist());time.sleep(.12);self.hold_and_stow(require_hold=not pickup)
    if len(self.scans)<4:raise ValueError('missing laser')
    if self.validate_visible_initial_modes:
     from .scan_synchronization import select_synchronized_scan
     def exact_tf_ready(scan):
      t=rclpy.time.Time.from_msg(scan.header.stamp);return self.buffer.can_transform('odom','base_footprint',t) and self.buffer.can_transform('base_footprint',scan.header.frame_id,t)
     scan=select_synchronized_scan(self.scans,self.get_clock().now().nanoseconds*1e-9,last_stamp,exact_tf_ready)
     if scan is None:
      self.command(Twist());quiet=0;tf_misses+=1
      if not self.retry_unavailable_scan_tf or tf_misses>3:raise ValueError('no fresh unconsumed laser with processed exact-time TF')
      continue
    else:scan=list(self.scans)[-3]
    stamp=scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9
    if stamp==last_stamp:continue
    try:
     odom_current=planar(self.lookup_transform('odom','base_footprint',rclpy.time.Time.from_msg(scan.header.stamp)));prediction=predict_odometry(q,odom_previous,odom_current)
     if pickup and override:
      new,record=self.alternate_pickup_scan(scan,prediction,phase)
     else:
      new,record=self.fit_scan(scan,prediction,lock_position=phase!='straight')
     if np.linalg.norm(new[:2]-q[:2])>.04 or abs(wrap(new[2]-q[2]))>.08:raise ValueError('implausible feedback jump')
     tf_misses=0
    except TransformException as e:
     # A scan without its exact-time transform cannot justify a motion pulse.
     # Keep the last accepted odometry reference, stop, and await a new scan.
     # Joint/contact freshness and the unchanged total deadline apply each loop.
     self.command(Twist());quiet=0;tf_misses+=1
     if not self.retry_unavailable_scan_tf or tf_misses>3:raise
     self.evidence('precision_tf_skip',{'stamp_sim':stamp,'consecutive':tf_misses,'reason':str(e),'zero_velocity_commanded':True,'state_advanced':False,'truth_used':False})
     continue
    except ValueError as error:
     if pickup and override and str(error).startswith('uncertain laser/map fit'):
      source=rclpy.time.Time.from_msg(scan.header.stamp)
      try:laser=planar(self.lookup_transform('base_footprint',scan.header.frame_id,source)).tolist()
      except TransformException:laser=None
      self.evidence('pickup_redock_rejected_scan',{'source_sim_s':stamp,'frame':scan.header.frame_id,
                    'angle_min_rad':scan.angle_min,'angle_increment_rad':scan.angle_increment,
                    'ranges_m':[float(r) if math.isfinite(r) else None for r in scan.ranges],
                    'laser_in_base_planar':laser,'predicted_state':prediction.tolist(),
                    'phase':phase,'lock_position':phase!='straight','reason':str(error),'truth_used':False})
     if recoveries>=2 or phase!='straight':raise
     self.command(Twist());time.sleep(.5);new,observations,relock_stamp=self.stationary_fit();recoveries+=1;odom_previous=planar(self.lookup_transform('odom','base_footprint',rclpy.time.Time.from_msg(relock_stamp)))
     if np.linalg.norm(new[:2]-goal_world[:2])>.65 or not self.footprint_safe(new):raise ValueError('relocalization outside safe docking region')
     self.evidence('precision_recovery',{'old':q.tolist(),'new':new.tolist(),'observations':observations,'truth_used':False,'state_trace':list(self.state_trace) if self.state_trace_enabled else [],'state_counts':dict(self.state_counts) if self.state_trace_enabled else {},'trace_enabled':self.state_trace_enabled});q=new;cq=control(q);quiet=0;last_stamp=relock_stamp.sec+relock_stamp.nanosec*1e-9
     phase=self.registered_docking_phase(cq,goal,outer,direction)
     continue
    last_stamp=stamp;q=new;cq=control(q);odom_previous=odom_current
    if not self.footprint_safe(q):raise ValueError('current footprint intersects kitchen geometry')
    cmd=Twist();delta=outer[:2]-cq[:2]
    if phase=='back_out':
     remaining_back=direction*(cq[1]-outer[1])
     if remaining_back<.008:phase='outer'
     else:cmd.linear.x=-float(min(.04,.7*remaining_back));cmd.angular.z=float(np.clip(1.2*wrap(goal[2]-cq[2]),-.12,.12))
    if phase=='outer':
     rho=np.linalg.norm(delta)
     if rho<.012:phase='align'
     else:
      alpha=wrap(math.atan2(delta[1],delta[0])-cq[2]);cmd.angular.z=float(np.clip(1.5*alpha,-.22,.22))
      if abs(alpha)<.10:cmd.linear.x=float(min(.06,.8*rho))
    if phase=='align':
     error=wrap(goal[2]-cq[2])
     if abs(error)<.012:phase='straight'
     else:cmd.angular.z=float(np.clip(1.5*error,-.20,.20))
    if phase=='straight':
     remaining=direction*(goal[1]-cq[1]);yaw=wrap(goal[2]-cq[2]);lateral=cq[0]-goal[0]
     if remaining<-.015 or abs(lateral)>.035:raise ValueError('precision corridor exceeded')
     if abs(remaining)<(.004 if pickup else .008) and abs(yaw)<(.025 if pickup else .018) and (np.linalg.norm(cq[:2]-goal[:2])<.020 if pickup else abs(lateral)<.02):
      quiet+=1
      if quiet>=3:break
     else:
      quiet=0;cmd.linear.x=float(min(.045,max(0,.7*remaining)))
      if guide_alt_pickup and (record.get('first_visible') or {}).get('passed'):
       # Use the remaining forward travel to correct cross-track error.
       # Restore the goal heading before the original three-scan settle gate.
       blend=float(np.clip((remaining-.025)/.05,0.,1.))
       offset=float(np.clip(math.atan2(lateral,max(.13,remaining)),-.08,.08))*blend
       cmd.angular.z=float(np.clip(1.8*wrap(yaw+offset),-.12,.12))
       record['empty_alternate_lateral_guidance']={'heading_offset_rad':offset,'lateral_error_m':lateral,
          'remaining_m':remaining,'original_swept_footprint_check':True}
      else:
       cmd.angular.z=float(np.clip(1.8*yaw+direction*1.8*lateral,-.12,.12))
    # Check the commanded swept footprint before each bounded pulse.
    for dt in np.linspace(0,.6,7):
     predicted=q+np.array([math.cos(q[2])*cmd.linear.x*dt,math.sin(q[2])*cmd.linear.x*dt,cmd.angular.z*dt])
     if not self.footprint_safe(predicted):raise ValueError('commanded footprint corridor blocked')
    log.append({'wall':time.monotonic(),'sim':self.get_clock().now().nanoseconds*1e-9,'phase':phase,'pose':q.tolist(),'linear':cmd.linear.x,'angular':cmd.angular.z,'fit':record});self.evidence('precision_progress',{'phase':phase,'pose':q.tolist(),'elapsed':time.monotonic()-start}) if len(log)%20==0 else None;self.command(cmd);time.sleep(.18);self.command(Twist())
   else:raise ValueError('180s final docking deadline')
   self.command(Twist());time.sleep(.6)
   final_visual=bool(pickup and override and self.checkpoint_map is not None and self.starts is self.checkpoint_map[0])
   final,records,stamp=self.stationary_fit(q,verify_reference_mode=final_visual,
       reference_near_range=bool(final_visual and os.environ.get('MIE1075_R5_LASER_NEAR_RANGE')=='1'))
   if np.linalg.norm(final[:2]-goal_world[:2])>.025 or abs(wrap(final[2]-goal_world[2]))>.025:raise ValueError('final measured docking tolerance failed')
   if pickup:
    odom=planar(self.lookup_transform('odom','base_footprint',rclpy.time.Time.from_msg(stamp)))
    self.pickup_anchor=(final.copy(),odom,stamp)
   self.reference=final.copy();final_estimate=final.tolist();final_scan_sim=stamp.sec+stamp.nanosec/1e9;self.publish_pose(final,stamp);response.success=True;response.message='Laser-feedback final docking verified';self.get_logger().info('Stage3 PRECISION DOCK VERIFIED '+str(final.tolist()))
  except Exception as e:response.success=False;response.message=str(e);self.get_logger().error('Stage3 precise docking stopped: '+str(e))
  finally:self.starts,self.delta,self.lens=original_map;self.command(Twist());self.evidence('precision_pickup' if pickup else 'precision_dock',{'success':response.success,'message':response.message,'goal':goal_world.tolist(),'control_frame_rotation_rad':angle,'last_estimate':q.tolist() if q is not None else None,'last_feedback_scan_sim_s':last_stamp,'verified_final_scan_sim_s':final_scan_sim,'verified_final_pose':final_estimate,'wall_seconds':time.monotonic()-start,'samples':log,'truth_used':False,'state_trace':list(self.state_trace) if self.state_trace_enabled else [],'state_counts':dict(self.state_counts) if self.state_trace_enabled else {},'trace_enabled':self.state_trace_enabled})
  return response

def main():
 rclpy.init();node=Docking();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
 try:executor.spin()
 finally:executor.shutdown();node.destroy_node();rclpy.try_shutdown()
