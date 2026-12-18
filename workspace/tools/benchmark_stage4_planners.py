#!/usr/bin/env python3
"""Actual Nav2 action benchmark on one static kitchen costmap; no motion/Gazebo."""
import os,time,json,subprocess,signal,math,hashlib,datetime
from pathlib import Path
import numpy as np,yaml,psutil
ROOT=Path(__file__).resolve().parents[1];out=ROOT/'docs/verification/stage4/planners';out.mkdir(exist_ok=True);logs=ROOT/'log/stage4/planner_benchmark';logs.mkdir(exist_ok=True)
config={
 'map_server':{'ros__parameters':{'use_sim_time':False,'yaml_filename':str(ROOT/'src/mobile_manipulator_gazebo/config/kitchen_stage1.yaml')}},
 'planner_server':{'ros__parameters':{'use_sim_time':False,'expected_planner_frequency':1.,'planner_plugins':['AStar','Hybrid'],'AStar':{'plugin':'nav2_navfn_planner::NavfnPlanner','use_astar':True,'allow_unknown':False,'tolerance':.1},'Hybrid':{'plugin':'nav2_smac_planner::SmacPlannerHybrid','tolerance':.1,'downsample_costmap':False,'allow_unknown':False,'max_iterations':100000,'max_on_approach_iterations':1000,'max_planning_time':5.,'motion_model_for_search':'REEDS_SHEPP','angle_quantization_bins':72,'minimum_turning_radius':.6,'reverse_penalty':2.,'change_penalty':0.,'non_straight_penalty':1.2,'cost_penalty':2.,'smooth_path':True}}},
 'global_costmap':{'global_costmap':{'ros__parameters':{'use_sim_time':False,'global_frame':'map','robot_base_frame':'base_footprint','update_frequency':1.,'publish_frequency':1.,'transform_tolerance':.5,'resolution':.05,'footprint':'[[0.505,0.36],[0.505,-0.36],[-0.505,-0.36],[-0.505,0.36]]','plugins':['static_layer','inflation_layer'],'static_layer':{'plugin':'nav2_costmap_2d::StaticLayer','map_subscribe_transient_local':True},'inflation_layer':{'plugin':'nav2_costmap_2d::InflationLayer','inflation_radius':.45,'cost_scaling_factor':2.}}}}
}
(logs/'params.yaml').write_text(yaml.safe_dump(config,sort_keys=False));(out/'parameters.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
env=os.environ.copy();env.update(ROS_DOMAIN_ID='229',ROS_LOG_DIR=str(logs/'ros'),ROS_HOME=str(logs/'ros_home'),FASTDDS_BUILTIN_TRANSPORTS='UDPv4');os.environ.update(env)
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from lifecycle_msgs.srv import GetState
rclpy.init();node=rclpy.create_node('stage4_planner_benchmark');others=[x for x in node.get_node_names() if x!='stage4_planner_benchmark'];assert not others,others
commands=[['ros2','run','nav2_map_server','map_server','--ros-args','--params-file',str(logs/'params.yaml')],['ros2','run','tf2_ros','static_transform_publisher','--x','4.5','--y','2.5','--frame-id','map','--child-frame-id','base_footprint'],['ros2','run','nav2_planner','planner_server','--ros-args','--params-file',str(logs/'params.yaml')],['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args','-p','autostart:=true','-p',"node_names:=['map_server','planner_server']"]]
owned=[];rows=[];start=time.monotonic()
def save():
 (out/'results.json').write_text(json.dumps({'rows':rows,'scope':'actual Nav2 static planning actions, no navigation execution; same map/footprint/inflation; Hybrid has REEDS_SHEPP radius .6m constraint that Navfn lacks','wall_seconds':time.monotonic()-start},indent=2)+'\n')
try:
 for i,c in enumerate(commands):
  f=(logs/f'process_{i}.log').open('w');owned.append((subprocess.Popen(c,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True),f))
 client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose');assert client.wait_for_server(timeout_sec=40),'planner action unavailable'
 active=node.create_client(GetState,'/planner_server/get_state');assert active.wait_for_service(timeout_sec=10)
 deadline=time.monotonic()+35
 while time.monotonic()<deadline:
  f=active.call_async(GetState.Request());rclpy.spin_until_future_complete(node,f,timeout_sec=2)
  if f.done() and f.result().current_state.id==3:break
  time.sleep(.3)
 else:raise RuntimeError('planner failed to activate')
 time.sleep(2)
 pairs=[('east_aisle',[4.5,2.5,math.pi/2],[4.5,-2.5,-math.pi/2]),('cross_kitchen',[-4.,0.,0.],[4.5,2.5,math.pi/2]),('south_aisle',[-3.,-2.5,0.],[4.5,-2.5,0.])]
 for repetition in range(3):
  for name,s,g in pairs:
   for planner in (['AStar','Hybrid'] if repetition%2==0 else ['Hybrid','AStar']):
    goal=ComputePathToPose.Goal();goal.use_start=True;goal.planner_id=planner
    for target,values in [(goal.start,s),(goal.goal,g)]:target.header.frame_id='map';target.header.stamp=node.get_clock().now().to_msg();target.pose.position.x,target.pose.position.y=values[:2];target.pose.orientation.z=math.sin(values[2]/2);target.pose.orientation.w=math.cos(values[2]/2)
    t=time.perf_counter();f=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,f,timeout_sec=10);assert f.done();handle=f.result();row={'planner':planner,'pair':name,'repetition':repetition+1,'start':s,'goal':g,'accepted':handle.accepted}
    if handle.accepted:
     f=handle.get_result_async();rclpy.spin_until_future_complete(node,f,timeout_sec=12)
     if f.done():
      result=f.result();r=result.result;points=np.array([[x.pose.position.x,x.pose.position.y] for x in r.path.poses]);row.update(status=result.status,error_code=r.error_code,error_msg=r.error_msg,wall_latency_ms=(time.perf_counter()-t)*1000,planning_time_ms=(r.planning_time.sec+r.planning_time.nanosec*1e-9)*1000,path_points=len(points),path_length_m=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum()) if len(points)>1 else None,path_xy=points.tolist(),path_yaw=[2*math.atan2(x.pose.orientation.z,x.pose.orientation.w) for x in r.path.poses])
     else:row['timeout']=True;handle.cancel_goal_async()
    rows.append(row);save();print(planner,name,repetition+1,row.get('error_code'),row.get('path_length_m'),flush=True)
finally:
 save();events=[]
 for p,f in reversed(owned):
  try:os.killpg(p.pid,signal.SIGINT);p.wait(timeout=12)
  except ProcessLookupError:pass
  except subprocess.TimeoutExpired:
   os.killpg(p.pid,signal.SIGTERM)
   try:p.wait(timeout=4)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
  events.append({'pid':p.pid,'returncode':p.returncode});f.close()
 (out/'process_exits.json').write_text(json.dumps(events,indent=2)+'\n');node.destroy_node();rclpy.try_shutdown()
