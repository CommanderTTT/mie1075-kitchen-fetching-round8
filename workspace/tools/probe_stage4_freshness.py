#!/usr/bin/env python3
"""Read-only state/scene observation plus no-motion docking calculation probe."""
import os,time,json
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from moveit_msgs.srv import GetPlanningScene,GetStateValidity
from stage3_durable_evidence import atomic_json
out=Path(os.environ['GRASP_EVIDENCE']);rclpy.init();n=rclpy.create_node('stage4_freshness_observer',parameter_overrides=[Parameter('use_sim_time',value=True)])
start=time.monotonic();samples=[];clocks=[];scenes=[];last=0.;f=None;v=None;validity=None
stream=(out/'freshness_bus.jsonl').open('w')
def joint(m,info):
 global last
 now=time.monotonic()
 if now-last<.03:return
 last=now
 row={'wall':now,'unix_ns':time.time_ns(),'clock_sim':n.get_clock().now().nanoseconds*1e-9,'stamp_sim':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'names':list(m.name),'positions':list(m.position),'source_unix_ns':info['source_timestamp'],'received_unix_ns':info['received_timestamp'],'gid':list(info.get('publisher_gid',[]))}
 stream.write(json.dumps(row)+'\n');samples.append(row)
n.create_subscription(JointState,'/joint_states',joint,qos_profile_sensor_data)
n.create_subscription(Clock,'/clock',lambda m:clocks.append([time.monotonic(),m.clock.sec+m.clock.nanosec*1e-9]),qos_profile_sensor_data)
c=n.create_client(Trigger,'/stage4/probe_freshness');scene=n.create_client(GetPlanningScene,'/get_planning_scene');valid=n.create_client(GetStateValidity,'/check_state_validity');sf=None;last_scene=0.
while time.monotonic()-start<95:
 rclpy.spin_once(n,timeout_sec=.01);elapsed=time.monotonic()-start
 if elapsed>30 and f is None and c.service_is_ready():f=c.call_async(Trigger.Request())
 if elapsed>32 and time.monotonic()-last_scene>3 and scene.service_is_ready() and (sf is None or sf.done()):
  req=GetPlanningScene.Request();req.components.components=2|4|16|32;sf=scene.call_async(req);last_scene=time.monotonic()
 if sf is not None and sf.done():
  m=sf.result().scene;scenes.append({'wall':time.monotonic(),'clock_sim':n.get_clock().now().nanoseconds*1e-9,'stamp_sim':m.robot_state.joint_state.header.stamp.sec+m.robot_state.joint_state.header.stamp.nanosec*1e-9,'names':list(m.robot_state.joint_state.name),'positions':list(m.robot_state.joint_state.position),'attached_ids':[x.object.id for x in m.robot_state.attached_collision_objects],'world_ids':[x.id for x in m.world.collision_objects]})
  if valid.service_is_ready():req=GetStateValidity.Request();req.robot_state=m.robot_state;req.group_name='ur_manipulator';v=valid.call_async(req)
  sf=None
 if v is not None and v.done():
  rr=v.result();validity={'valid':rr.valid,'contacts':[[x.contact_body_1,x.contact_body_2,x.depth] for x in rr.contacts]};v=None
 if f is not None and f.done():break
stream.flush();os.fsync(stream.fileno());stream.close()
steady=[c for c in clocks if c[0]-start>30]
result={'probe_success':f.result().success if f and f.done() else None,'probe_message':f.result().message if f and f.done() else None,'wall_seconds':time.monotonic()-start,'samples':len(samples),'scene_samples':scenes,'last_validity':validity,'average_rtf':(steady[-1][1]-steady[0][1])/(steady[-1][0]-steady[0][0]) if len(steady)>1 else None,'no_motion_commands':True}
atomic_json(out/'freshness_result.json',result);atomic_json(out/'outcome.json',{'goal_sent':False,'freshness_probe':result,'finished_sim':n.get_clock().now().nanoseconds*1e-9});n.destroy_node();rclpy.try_shutdown()
