#!/usr/bin/env python3
"""Passive profiler. No motion, reset, perception request or lifecycle commands."""
import os,time,json,collections,threading,math,subprocess,signal
from pathlib import Path
import psutil,numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,LaserScan,JointState
from rosgraph_msgs.msg import Clock
from moveit_msgs.srv import GetPlanningScene
from gz.transport13 import Node as GzNode
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.msgs10.image_pb2 import Image as GzImage
from google.protobuf.json_format import MessageToDict
from stage3_durable_evidence import atomic_json
ROOT=Path(__file__).resolve().parents[1];out=Path(os.environ['GRASP_EVIDENCE']);assert out.is_relative_to(ROOT)
rclpy.init();n=rclpy.create_node('stage4_passive_profile',parameter_overrides=[Parameter('use_sim_time',value=True)]);start=time.monotonic();counts=collections.defaultdict(list);details={};clock=[];stats=[];resources=[];last={};thread_last={};labels={};lock=threading.RLock();graphs=[];joint_sub=None
def receive(topic,m):
 st=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;wall=time.monotonic();counts[topic].append([wall,st]);
 if topic not in details:details[topic]={'frame':m.header.frame_id,'width':getattr(m,'width',None),'height':getattr(m,'height',None),'encoding':getattr(m,'encoding',None),'ranges':len(m.ranges) if hasattr(m,'ranges') else None}
 if isinstance(m,Image) and m.encoding=='32FC1' and len(counts[topic])%30==0:
  values=np.frombuffer(m.data,np.float32);details[topic]['last_valid_depth_fraction']=float(np.mean(np.isfinite(values)&(values>.1)&(values<3)))
for topic,typ in [('/wrist_camera/camera_info',CameraInfo),('/scan',LaserScan)]:n.create_subscription(typ,topic,lambda m,t=topic:receive(t,m),qos_profile_sensor_data)
n.create_subscription(Clock,'/clock',lambda m:clock.append([time.monotonic(),m.clock.sec+m.clock.nanosec*1e-9]),10)
gz=GzNode()
def stat(m):
 with lock:stats.append({'wall':time.monotonic(),'msg':MessageToDict(m,preserving_proto_field_name=True)})
gz.subscribe(WorldStatistics,'/world/simple_maze/stats',stat)
# Same two diagnostic-camera transport subscriptions as existing full-mission observer.
for topic in ['/pick_camera/image','/place_camera/image']:
 gz.subscribe(GzImage,topic,lambda m,t=topic:counts[t].append([time.monotonic(),n.get_clock().now().nanoseconds*1e-9]))
counter_log=(out/'native_counter.log').open('w');counter=subprocess.Popen([str(ROOT/'build/stage4_timing/stage4_sensor_counter'),str(out/'native_sensor_rates.json')],stdout=counter_log,stderr=subprocess.STDOUT)
root=psutil.Process(os.getppid());prevwall=start;nextsample=start;duration=float(os.environ.get('PERF_SECONDS','85'));warmup=30.;scene=n.create_client(GetPlanningScene,'/get_planning_scene')
def sample():
 global prevwall
 now=time.monotonic();dt=now-prevwall;procs=[];threads=[]
 for p in root.children(recursive=True):
  try:
   t=p.cpu_times();v=t.user+t.system;old=last.get(p.pid);last[p.pid]=v;cmd=p.cmdline();labels[str(p.pid)]={'name':p.name(),'command':cmd};procs.append({'pid':p.pid,'cpu_core_percent':100*(v-old)/dt if old is not None else None,'rss':p.memory_info().rss})
   for th in p.threads():
    key=(p.pid,th.id);v=th.user_time+th.system_time;old=thread_last.get(key);thread_last[key]=v
    if old is not None:
     cpu=100*(v-old)/dt
     if cpu>1:
      try:name=Path(f'/proc/{p.pid}/task/{th.id}/comm').read_text().strip()
      except OSError:name='unknown'
      threads.append({'pid':p.pid,'tid':th.id,'name':name,'cpu_core_percent':cpu})
  except (psutil.NoSuchProcess,psutil.AccessDenied):pass
 resources.append({'wall':now,'sim':n.get_clock().now().nanoseconds*1e-9,'processes':procs,'top_threads':sorted(threads,key=lambda x:-x['cpu_core_percent'])[:16],'host_memory_percent':psutil.virtual_memory().percent});prevwall=now
 graphs.append({'wall':now,'wrist_points_subscribers':n.count_subscribers('/wrist_camera/points'),'front_points_subscribers':n.count_subscribers('/camera/points'),'moveit_service_ready':scene.service_is_ready()})
 atomic_json(out/'performance_progress.json',{'elapsed':now-start,'sim':n.get_clock().now().nanoseconds*1e-9,'counts':{k:len(v) for k,v in counts.items()}})
try:
 while time.monotonic()-start<duration:
  rclpy.spin_once(n,timeout_sec=.01)
  elapsed=time.monotonic()-start
  if 12<elapsed<20 and joint_sub is None:joint_sub=n.create_subscription(JointState,'/joint_states',lambda m:receive('/joint_states',m),qos_profile_sensor_data)
  if elapsed>=20 and joint_sub is not None:n.destroy_subscription(joint_sub);joint_sub=None
  if time.monotonic()>nextsample:sample();nextsample=time.monotonic()+2
finally:
 counter.send_signal(signal.SIGINT)
 try:counter.wait(timeout=8)
 except subprocess.TimeoutExpired:counter.terminate();counter.wait(timeout=4)
 counter_log.close()
 result={'duration_wall':time.monotonic()-start,'warmup_wall':warmup,'rates':{},'clock':clock,'stats':stats,'resources':resources,'process_labels':labels,'graphs':graphs,'details':details,'no_robot_commands':True,'first_messages_wall':{k:v[0][0] for k,v in counts.items() if v}}
 for topic,values in counts.items():
  values=np.array(values if topic=='/joint_states' else [v for v in values if v[0]-start>=warmup]);rate=None
  if len(values)>1:rate={'messages':len(values),'wall_hz':float((len(values)-1)/(values[-1,0]-values[0,0])),'sim_hz':float((len(values)-1)/(values[-1,1]-values[0,1])) if values[-1,1]>values[0,1] else None}
  result['rates'][topic]=rate
 steady=np.array([c for c in clock if c[0]-start>=warmup]);result['average_rtf']=float((steady[-1,1]-steady[0,1])/(steady[-1,0]-steady[0,0])) if len(steady)>1 else None
 result['median_rtf']=float(np.median([r['msg'].get('real_time_factor',0) for r in stats if r['wall']-start>=warmup])) if stats else None
 if (out/'native_sensor_rates.json').exists():result['native_sensor_measurement']=json.load(open(out/'native_sensor_rates.json'))
 result['rgb_depth_equal_stamp_count']=len(set(x[1] for x in counts['/wrist_camera/image'])&set(x[1] for x in counts['/wrist_camera/depth_image']))
 atomic_json(out/'performance_profile.json',result);atomic_json(out/'outcome.json',{'goal_sent':False,'profile_only':True,'finished_sim':n.get_clock().now().nanoseconds*1e-9});n.destroy_node();rclpy.try_shutdown()
