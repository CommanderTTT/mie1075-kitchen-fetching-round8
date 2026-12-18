#!/usr/bin/env python3
"""Saved-state, orientation-preserving carry screening. No execution or GT reads."""
import json,os,copy,time,itertools,xml.etree.ElementTree as ET
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np,yaml,rclpy
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene,GetCartesianPath
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.spatial.transform import Rotation
from short_object_fk import transforms,arm_bounds
R=Path(__file__).resolve().parents[1]
def fix(v):
 if isinstance(v,dict):return {k:(ord(x) if k=='operation' and isinstance(x,str) else fix(x)) for k,x in v.items()}
 if isinstance(v,list):return [fix(x) for x in v]
 return v
def bounds_task(item):
 index,urdf,names,q,relative,spec=item;robot=ET.fromstring(urdf);joints=dict(zip(names,q));result=arm_bounds(robot,joints);tool=transforms(robot,joints)['ur5e_tool0'];object_pose=tool@np.array(relative);theta=np.linspace(0,2*np.pi,180,endpoint=False);pts=np.concatenate([np.c_[spec['radius']*np.cos(theta),spec['radius']*np.sin(theta),np.full(len(theta),z)] for z in [-spec['height']/2,spec['height']/2]]);p=pts@object_pose[:3,:3].T+object_pose[:3,3];result['payload_min']=p.min(0).tolist();result['payload_max']=p.max(0).tolist();result['payload_inside_footprint']=bool((abs(p[:,0])+.020<=.495).all() and (abs(p[:,1])+.020<=.34).all());return index,result
if __name__=='__main__':
 cls=os.environ.get('KITCHEN_PROBE_CLASS','mustard_bottle');source=R/'log/grasp_stage3/runtime'/('session_20261027_230821_412700' if cls=='mustard_bottle' else 'session_20261027_221242_738592');out=Path(os.environ['PLACE_PROBE_OUTPUT']);spec=json.load(open(R/'src/perception_stage2/perception_stage2/kitchen_objects.json'))['objects'][cls];scene=PlanningScene();file=sorted(source.glob('native_check_*_scene.yaml'))[-1];set_message_fields(scene,fix(yaml.safe_load(file.read_text())));scene.is_diff=False;start=copy.deepcopy(scene.robot_state);urdf=(source/'robot.urdf').read_text();robot=ET.fromstring(urdf);names=start.joint_state.name;q=start.joint_state.position;tool=transforms(robot,dict(zip(names,q)))['ur5e_tool0'];orientation=Rotation.from_matrix(tool[:3,:3]).as_quat();relative=np.eye(4);relative[:3,:3]=Rotation.from_euler('y',-np.pi/2).as_matrix();relative[:3,3]=[0.,0.,.055]
 # Geometrically symmetric side envelope, semantic object axis is -toolX.
 # Exact class shape not shrunk, live scene copied without mutation per request.
 rclpy.init();n=rclpy.create_node('loaded_carry_screen');pub=n.create_publisher(JointState,'/joint_states',10)
 def publish():
  m=copy.deepcopy(start.joint_state);m.header.stamp=n.get_clock().now().to_msg();pub.publish(m)
 n.create_timer(.04,publish)
 def call(typ,name,request):
  c=n.create_client(typ,name);assert c.wait_for_service(timeout_sec=10);f=c.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=12);assert f.done();return f.result()
 req=ApplyPlanningScene.Request();req.scene=scene;assert call(ApplyPlanningScene,'/apply_planning_scene',req).success;rows=[];tasks=[];t0=time.monotonic()
 for preheight,x,y,z in itertools.product([None,1.05],[.20,.30,.40],[-.12,0.,.12],[.90,1.05,1.20]):
  req=GetCartesianPath.Request();req.header.frame_id='base_footprint';req.start_state=start;req.group_name='robot_arm';req.link_name='ur5e_tool0';req.max_step=.005;req.avoid_collisions=True;req.max_velocity_scaling_factor=.10;req.max_acceleration_scaling_factor=.10
  for xyz in ([list(tool[:3,3]*[1,1,0]+[0,0,preheight])] if preheight else [])+[[x,y,z]]:
   p=Pose();p.position.x,p.position.y,p.position.z=map(float,xyz);p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,orientation);req.waypoints.append(p)
  result=call(GetCartesianPath,'/compute_cartesian_path',req);row={'index':len(rows),'tcp_xyz':[x,y,z],'preheight':preheight,'fraction':result.fraction,'code':result.error_code.val}
  if result.fraction>.999:
   traj=result.solution.joint_trajectory;row['joint_names']=list(traj.joint_names);row['endpoint']=list(traj.points[-1].positions);row['cartesian_trajectory']=message_to_ordereddict(traj);tasks.append((row['index'],urdf,list(traj.joint_names)+['finger_left_joint','finger_right_joint'],list(traj.points[-1].positions)+[.06,.06],relative.tolist(),spec))
  rows.append(row);(out/'carry_candidates.json').write_text(json.dumps({'class':cls,'source_scene':str(file),'no_execution':True,'rows':rows},indent=2))
 # Expensive exact collision-vertex FK checks are independent and process isolated.
 with ProcessPoolExecutor(max_workers=4) as pool:
  for index,bounds in pool.map(bounds_task,tasks):rows[index]['endpoint_mesh_bounds']=bounds
 result={'class':cls,'source_scene':str(file),'source_joint_state':message_to_ordereddict(start.joint_state),'preserved_tool_quaternion_xyzw':orientation.tolist(),'runtime_pose_input':'recorded robot joints/scene only; no simulator object pose read','no_execution':True,'workers_for_mesh_geometry':4,'wall_seconds':time.monotonic()-t0,'rows':rows};(out/'carry_candidates.json').write_text(json.dumps(result,indent=2));print('connected',len(tasks),'footprint safe',sum(v.get('endpoint_mesh_bounds',{}).get('inside_original_xy_footprint',False) and v.get('endpoint_mesh_bounds',{}).get('payload_inside_footprint',False) for v in rows),'/',len(rows));n.destroy_node();rclpy.shutdown()
