#!/usr/bin/env python3
"""Only accepted camera trajectories; source-time captures; truth separate evaluation."""
import os,json,time,math,copy,threading,shutil
from pathlib import Path
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory
from moveit_msgs.msg import RobotState,Constraints,JointConstraint,PlanningSceneComponents,AllowedCollisionEntry
from moveit_msgs.srv import GetMotionPlan,GetStateValidity,GetPlanningScene,ApplyPlanningScene
from tf2_ros import Buffer,TransformListener
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from rosidl_runtime_py.set_message import set_message_fields
from std_msgs.msg import String
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from google.protobuf.json_format import MessageToDict
R=Path(__file__).resolve().parents[1];out=Path(os.environ['GRASP_EVIDENCE']);assert out.is_relative_to(R);rclpy.init();n=rclpy.create_node('stage4_active_observer',parameter_overrides=[Parameter('use_sim_time',value=True)]);joint=None;last_joint_wall=None;joint_values={};joint_stamps={};joint_velocities={};tf=Buffer();listener=TransformListener(tf,n);events=[];truths=[];perception=[];lock=threading.Lock();deadline=time.monotonic()+330;startwall=time.monotonic()
def write(name,value):
 tmp=out/(name+'.tmp');tmp.write_text(json.dumps(value,indent=2)+'\n');tmp.replace(out/name)
def event(kind,**kwargs):
 row={'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'kind':kind,**kwargs};events.append(row)
 with (out/'active_events.jsonl').open('a') as f:f.write(json.dumps(row)+'\n');f.flush();os.fsync(f.fileno())
def received(m):
 global joint,last_joint_wall
 stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 for i,name in enumerate(m.name):
  if i>=len(m.position) or stamp<joint_stamps.get(name,-1):continue
  joint_values[name]=m.position[i];joint_stamps[name]=stamp;joint_velocities[name]=m.velocity[i] if i<len(m.velocity) else None
 joint=m;last_joint_wall=time.monotonic()
n.create_subscription(JointState,'/joint_states',received,qos_profile_sensor_data);gz=GzNode()
def poses(m):
 d=MessageToDict(m,preserving_proto_field_name=True)
 with lock:truths.append({'wall':time.monotonic(),'message':d})
gz.subscribe(Pose_V,'/world/simple_maze/pose/info',poses)
pub=n.create_publisher(String,'/perception/request',10)
n.create_subscription(String,'/perception/result',lambda m:perception.append({'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'result':json.loads(m.data)}),10)
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  if time.monotonic()>deadline:raise RuntimeError('trial deadline')
  rclpy.spin_once(n,timeout_sec=.025)
def call(kind,name,q,timeout=12):
 c=n.create_client(kind,name);assert c.wait_for_service(timeout_sec=timeout),name;f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout);assert f.done(),name;return f.result()
def state():
 spin(.05);assert joint is not None
 required=names+['finger_left_joint','finger_right_joint']
 if not all(name in joint_values for name in required):raise RuntimeError('missing arm/finger joints')
 now=n.get_clock().now().nanoseconds*1e-9;age=max(now-joint_stamps[name] for name in required)
 if not 0<=age<=.5:raise RuntimeError('arm state stale '+str(age))
 s=RobotState();s.is_diff=True;s.joint_state.name=list(joint_values);s.joint_state.position=[joint_values[name] for name in s.joint_state.name]
 # Consistent vector lengths: mixed arm/base publishers may send different subsets.
 # Do not copy base-only velocity arrays into a synthetic full robot joint list.
 if all(joint_velocities[name] is not None for name in s.joint_state.name):s.joint_state.velocity=[joint_velocities[name] for name in s.joint_state.name]
 s.joint_state.header.stamp=n.get_clock().now().to_msg();event('fresh_start_state',age_sim=age,reception_age_wall=time.monotonic()-last_joint_wall,names=list(s.joint_state.name),positions=list(s.joint_state.position),source_stamps={name:joint_stamps[name] for name in required});return s

names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']]
def plan(start,q):
 r=GetMotionPlan.Request();m=r.motion_plan_request;m.group_name='robot_arm';m.start_state=start;m.pipeline_id='ompl';m.planner_id='RRTConnectkConfigDefault';m.allowed_planning_time=3.;m.max_velocity_scaling_factor=.1;m.max_acceleration_scaling_factor=.1;c=Constraints()
 for name,value in zip(names,q):c.joint_constraints.append(JointConstraint(joint_name=name,position=float(value),tolerance_above=.0001,tolerance_below=.0001,weight=1.))
 m.goal_constraints=[c];a=call(GetMotionPlan,'/plan_kinematic_path',r).motion_plan_response
 if a.error_code.val!=1:raise RuntimeError('planning rejected '+str(a.error_code.val))
 # Extra dense state checks on full robot, including world object keepouts.
 previous=None;checked=0
 for point in a.trajectory.joint_trajectory.points:
  q=np.array(point.positions);steps=1 if previous is None else max(1,int(np.ceil(np.max(abs(q-previous))/.02)))
  for values in np.linspace(q if previous is None else previous,q,steps+1):
   v=GetStateValidity.Request();v.robot_state=copy.deepcopy(start);d=dict(zip(v.robot_state.joint_state.name,v.robot_state.joint_state.position));d.update(zip(a.trajectory.joint_trajectory.joint_names,values));v.robot_state.joint_state.name=list(d);v.robot_state.joint_state.position=list(d.values());v.group_name='';res=call(GetStateValidity,'/check_state_validity',v)
   if not res.valid:raise RuntimeError('trajectory collision '+str([(c.contact_body_1,c.contact_body_2,c.depth) for c in res.contacts]))
   checked+=1
  previous=q
 event('plan_checked',states=checked,planning_time=a.planning_time);return a.trajectory.joint_trajectory

def execute(trajectory,label):
 start=state();positions=dict(zip(start.joint_state.name,start.joint_state.position));first=trajectory.points[0]
 if max(abs(positions[name]-x) for name,x in zip(trajectory.joint_names,first.positions))>.015:raise RuntimeError('planned start drift')
 client=ActionClient(n,FollowJointTrajectory,'/joint_trajectory_controller/follow_joint_trajectory');assert client.wait_for_server(timeout_sec=10);g=FollowJointTrajectory.Goal();g.trajectory=trajectory;f=client.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=5);handle=f.result();assert handle and handle.accepted;event('motion_begin',label=label);f=handle.get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=65)
 if not f.done():
  cancel=handle.cancel_goal_async();rclpy.spin_until_future_complete(n,cancel,timeout_sec=3);raise RuntimeError('motion timeout; cancellation requested')
 answer=f.result();event('motion_end',label=label,status=answer.status,error=answer.result.error_code)
 if answer.status!=4 or answer.result.error_code!=0:raise RuntimeError('trajectory execution failed')
 spin(1.);s=state();actual=dict(zip(s.joint_state.name,s.joint_state.position));err=max(abs(actual[name]-x) for name,x in zip(trajectory.joint_names,trajectory.points[-1].positions));assert err<.02,'joint endpoint error';return s

def capture(view):
 target=n.get_clock().now().nanoseconds*1e-9+.8;chosen=None;limit=time.monotonic()+8
 while chosen is None and time.monotonic()<limit:
  spin(.15)
  for f in reversed(sorted((out/'frames').glob('*.json'))):
   m=json.loads(f.read_text());st=m.get('observation_stamp',{});stamp=st.get('sec',0)+st.get('nanosec',0)*1e-9
   if stamp>=target and m.get('rgb_stamp')==m.get('depth_stamp'):chosen=f;break
 if chosen is None:raise RuntimeError('no fresh synchronized frame within8wall seconds')
 m=json.loads(chosen.read_text());st=m['observation_stamp'];stamp=st['sec']+st['nanosec']*1e-9;tr=tf.lookup_transform('map','base_link',Time(seconds=st['sec'],nanoseconds=st['nanosec']));dest=out/'selected'/f'{view}.npz';dest.parent.mkdir(exist_ok=True);shutil.copy2(chosen.with_suffix('.npz'),dest);shutil.copy2(chosen,dest.with_suffix('.json'))
 def source(d):
  h=d['message'].get('header',{}).get('stamp',{});return int(h.get('sec',0))+int(h.get('nsec',h.get('nanosec',0)))*1e-9
 with lock:nearest=min(truths,key=lambda d:abs(source(d)-stamp));delta=source(nearest)-stamp
 if abs(delta)>.05:raise RuntimeError('truth evaluation time mismatch '+str(delta))
 write('selected/'+view+'.evaluation.json',{'truth':nearest,'truth_minus_observation_sim':delta,'map_from_base_at_source':convert(tr),'joint_state':convert(joint),'view':view,'frame_id':'base_link','observation_sim':stamp,'ground_truth_used_for_runtime':False});event('capture',view=view,stamp=stamp,truth_delta=delta)

try:
 while joint is None or not (out/'frames').exists() or not list((out/'frames').glob('*.npz')):spin(.2)
 while n.get_clock().now().nanoseconds<8e9:spin(.2)
 # Verify actual transformed planning scene has furniture and all three conservative zones.
 g=GetPlanningScene.Request();g.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY|PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
 for _ in range(30):
  scene=call(GetPlanningScene,'/get_planning_scene',g).scene;ids=[o.id for o in scene.world.collision_objects]
  if all(x in ids for x in ['kitchen_floor','yellow_observation_keepout','blue_observation_keepout','green_observation_keepout']):break
  spin(.4)
 assert all(x in ids for x in ['kitchen_floor','yellow_observation_keepout','blue_observation_keepout','green_observation_keepout'])
 write('initial_scene.json',convert(scene));matrix=scene.allowed_collision_matrix
 for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
  if name not in matrix.entry_names:
   matrix.entry_names.append(name)
   for row in matrix.entry_values:row.enabled.append(False)
   matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
 f=matrix.entry_names.index('kitchen_floor')
 for name in ['left_wheel_link','right_wheel_link']:
  i=matrix.entry_names.index(name);matrix.entry_values[f].enabled[i]=True;matrix.entry_values[i].enabled[f]=True
 a=ApplyPlanningScene.Request();a.scene.is_diff=True;a.scene.robot_state.is_diff=True;a.scene.allowed_collision_matrix=matrix;assert call(ApplyPlanningScene,'/apply_planning_scene',a).success
 if os.environ.get('GRASP_GUI')=='1':
  import subprocess
  probe=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True,timeout=3)
  matches=[line.strip() for line in probe.stdout.splitlines() if 'Gazebo' in line]
  audit=[]
  for line in matches:
   info=subprocess.run(['xwininfo','-id',line.split()[0]],capture_output=True,text=True,timeout=3)
   audit.append({'window':line,'viewable':'IsViewable' in info.stdout})
  write('gui_window.json',{'viewable':any(x['viewable'] for x in audit),'windows':audit,'display':os.environ.get('DISPLAY')})
 capture('initial');base=tf.lookup_transform('map','base_footprint',rclpy.time.Time());assert math.hypot(base.transform.translation.x-4.5,base.transform.translation.y-3.18)<.025,'base not at approved setup'
 approved=json.load(open(R/'docs/verification/stage4/active_vision_20261026/selected_views.json'));home=[approved['start_joints'][name] for name in names];routes=[]
 # Preplan complete roundtrip from ACTUAL state before sending any arm command.
 for item in approved['selected'][:3]:
  first=state();outward=plan(first,item['joints']);synthetic=copy.deepcopy(first);mapping=dict(zip(synthetic.joint_state.name,synthetic.joint_state.position));mapping.update(zip(names,item['joints']));synthetic.joint_state.name=list(mapping);synthetic.joint_state.position=list(mapping.values());synthetic.joint_state.velocity=[0.]*len(mapping);synthetic.joint_state.effort=[];back=plan(synthetic,home);routes.append((item,outward,back))
 write('approved_routes.json',[{'id':i['id'],'outbound':convert(a),'return':convert(b)} for i,a,b in routes]);event('all_roundtrips_passed',count=len(routes));print('ACTIVE_VISION_PHYSICAL_BEGIN: three checked camera moves; no task mission',flush=True)
 for item,preflight,back in routes:
  # Replan/check actual state before each outbound and return; no cached start execution.
  outward=plan(state(),item['joints']);execute(outward,'view_'+str(item['id']));capture('view_'+str(item['id']));pub.publish(String(data='blue_box'));spin(1.5);pub.publish(String(data='yellow_cylinder'));spin(.3);back=plan(state(),home);execute(back,'return_'+str(item['id']))
 event('complete');write('outcome.json',{'active_observation_physical_pass':True,'views':len(routes),'no_mission':True,'no_gripper_commands':True,'wall_seconds':time.monotonic()-startwall})
except BaseException as e:
 event('failure',error=type(e).__name__+': '+str(e));write('outcome.json',{'active_observation_physical_pass':False,'error':type(e).__name__+': '+str(e),'wall_seconds':time.monotonic()-startwall})
finally:
 write('perception_results.json',perception);write('truth_samples.json',truths);write('events.json',events);n.destroy_node();rclpy.try_shutdown()
