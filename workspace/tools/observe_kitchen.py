"""Read-only checks of revised map/static environment during the viewing session."""
import os,time,json,math
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, CameraInfo
from rosgraph_msgs.msg import Clock
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.pose_pb2 import Pose as GzPose
from gz.msgs10.boolean_pb2 import Boolean
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import JointTrajectory
from moveit_msgs.srv import GetPlanningScene
from tf2_ros import Buffer,TransformListener
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
out=Path(os.environ['KITCHEN_REVISION_EVIDENCE']);rclpy.init();node=rclpy.create_node('kitchen_revision_observer',parameter_overrides=[Parameter('use_sim_time',value=True)])
buffer=Buffer();listener=TransformListener(buffer,node);report={'cmd_vel_count':0,'trajectory_count':0,'images':{},'observation_feeds':{},'view_requests':[],'clock_samples':[]};subscriptions=[]
def map_cb(m):report['map']={'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,'origin':[m.info.origin.position.x,m.info.origin.position.y,m.info.origin.orientation.w],'data':list(m.data)}
def cmd(m):report['cmd_vel_count']+=1
def traj(m):report['trajectory_count']+=1
subscriptions.append(node.create_subscription(OccupancyGrid,'/map',map_cb,rclpy.qos.QoSProfile(depth=1,durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)))
subscriptions.append(node.create_subscription(Twist,'/cmd_vel',cmd,10))
for topic in ['/joint_trajectory_controller/joint_trajectory','/gripper_controller/joint_trajectory']:subscriptions.append(node.create_subscription(JointTrajectory,topic,traj,10))
def image(kind,m):
 entry=report['images'].setdefault(kind,{'count':0});entry['count']+=1;entry.update(width=m.width,height=m.height,encoding=m.encoding)
def info(m):report['camera_info']={'width':m.width,'height':m.height,'k':list(m.k)}
for kind,topic in [('rgb','/wrist_camera/image'),('depth','/wrist_camera/depth_image')]:subscriptions.append(node.create_subscription(Image,topic,lambda m,k=kind:image(k,m),rclpy.qos.qos_profile_sensor_data))
subscriptions.append(node.create_subscription(CameraInfo,'/wrist_camera/camera_info',info,rclpy.qos.qos_profile_sensor_data))
def clock(m):
 if 'start' in globals() and (not report['clock_samples'] or time.monotonic()-start-report['clock_samples'][-1][0]>5):report['clock_samples'].append([time.monotonic()-start,m.clock.sec+m.clock.nanosec*1e-9])
subscriptions.append(node.create_subscription(Clock,'/clock',clock,10))
client=node.create_client(GetPlanningScene,'/get_planning_scene');future=None;start=time.monotonic()
def poses(msg):
 if time.monotonic()-start<50:return
 if report.get('physical_pose_error') or time.monotonic()-report.get('last_pose_wall',0)<.5:return
 report['last_pose_wall']=time.monotonic()
 try:
  for p in msg.pose:
   if p.name=='workpiece':report['workpiece']={'xyz':[p.position.x,p.position.y,p.position.z],'q':[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]}
 except TypeError as error:report['physical_pose_error']=str(error)
gz=GzNode();gz.subscribe(Pose_V,'/world/simple_maze/pose/info',poses)
def feed(name,msg):report['observation_feeds'][name]=report['observation_feeds'].get(name,0)+1
for topic in ['overview_camera/image','pick_camera/image','place_camera/image']:
 gz.subscribe(GzImage,'/'+topic,lambda msg,n=topic:feed(n,msg))
last_view='';switched=set()
def view(name,xyz,pitch,yaw):
 pose=GzPose();pose.position.x,pose.position.y,pose.position.z=xyz
 pose.orientation.x=-math.sin(yaw/2)*math.sin(pitch/2);pose.orientation.y=math.cos(yaw/2)*math.sin(pitch/2);pose.orientation.z=math.sin(yaw/2)*math.cos(pitch/2);pose.orientation.w=math.cos(yaw/2)*math.cos(pitch/2)
 ok,reply=gz.request('/gui/move_to/pose',pose,GzPose,Boolean,1500)
 report['view_requests'].append({'view':name,'wall_seconds':time.monotonic()-start,'transport_ok':ok,'reply':reply.data if reply is not None else False})
 (out/'view_state.json').write_text(json.dumps({'view':name,'accepted':ok and reply.data}))

try:
 while time.monotonic()-start<85:
  rclpy.spin_once(node,timeout_sec=.1)
  elapsed=time.monotonic()-start
  if os.environ.get('KITCHEN_CYCLE_VIEWS')=='1' and elapsed>40 and 'overhead' not in switched:view('overhead',(1,-.2,13),math.pi/2,0);switched.add('overhead')
  if os.environ.get('KITCHEN_CYCLE_VIEWS')=='1' and elapsed>58 and 'oblique' not in switched:view('oblique',(-5,-7.3,7.4),.62,.70);switched.add('oblique')
  if time.monotonic()-start>65 and future is None and client.service_is_ready():
   req=GetPlanningScene.Request();req.components.components=16;future=client.call_async(req)
  if future is not None and future.done() and 'objects' not in report:
   objects=future.result().scene.world.collision_objects
   report['objects']=[{'id':o.id,'frame':o.header.frame_id,'xyz':[o.pose.position.x,o.pose.position.y,o.pose.position.z],'q':[o.pose.orientation.x,o.pose.orientation.y,o.pose.orientation.z,o.pose.orientation.w],'primitives':[{'size':list(p.dimensions),'xyz':[q.position.x,q.position.y,q.position.z]} for p,q in zip(o.primitives,o.primitive_poses)]} for o in objects]
   try:
    t=buffer.lookup_transform('map','base_footprint',rclpy.time.Time()).transform
    report['map_from_base']={'xyz':[t.translation.x,t.translation.y,t.translation.z],'q':[t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]}
   except Exception as exc:report['tf_error']=str(exc)
finally:
 report['wall_seconds']=time.monotonic()-start;(out/'revision_observed.json').write_text(json.dumps(report,indent=2)+'\n');node.destroy_node();rclpy.shutdown()
