#!/usr/bin/env python3
"""MoveIt-only deterministic viewpoint/roundtrip search; no execution clients."""
import os,json,math,itertools,time,copy
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import Pose,TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.srv import ApplyPlanningScene,GetStateValidity,GetPositionFK,GetMotionPlan,GetPlanningScene
from moveit_msgs.msg import CollisionObject,RobotState,AllowedCollisionEntry,Constraints,JointConstraint
from shape_msgs.msg import SolidPrimitive
from scipy.spatial.transform import Rotation
from rosidl_runtime_py.convert import message_to_ordereddict as convert
R=Path(__file__).resolve().parents[1];out=R/'docs/verification/stage4/active_vision_20261026';out.mkdir(exist_ok=True);rclpy.init();n=rclpy.create_node('stage4_view_search');names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];presets=json.load(open(R/'config/stage4/taskview_observation_poses.json'))['poses'];start=[presets['dock_ready'][x] for x in names];current=start[:];pub=n.create_publisher(JointState,'/joint_states',10)
n.create_timer(.05,lambda:pub.publish(JointState(header=Header(stamp=n.get_clock().now().to_msg()),name=names+['finger_left_joint','finger_right_joint'],position=current+[.04,.04])))
def call(kind,name,q,timeout=12):
 c=n.create_client(kind,name);assert c.wait_for_service(timeout_sec=timeout),name;f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout);assert f.done(),name;return f.result()
def state(q):
 s=RobotState();s.is_diff=True;s.joint_state.name=names+['finger_left_joint','finger_right_joint'];s.joint_state.position=list(q)+[.04,.04];return s
def valid(q):
 r=GetStateValidity.Request();r.robot_state=state(q);r.group_name='';a=call(GetStateValidity,'/check_state_validity',r);return a.valid,[{'pair':[c.contact_body_1,c.contact_body_2],'depth':c.depth} for c in a.contacts]
base=np.array([4.5,3.18,0.]);rb=Rotation.from_euler('z',math.pi/2).as_matrix();tf=StaticTransformBroadcaster(n);t=TransformStamped();t.header.frame_id='map';t.child_frame_id='base_footprint';t.transform.translation.x,t.transform.translation.y=base[:2];t.transform.rotation.z=math.sqrt(.5);t.transform.rotation.w=math.sqrt(.5);tf.sendTransform(t)
for _ in range(10):rclpy.spin_once(n,timeout_sec=.05)
r=ApplyPlanningScene.Request();r.scene.is_diff=True;r.scene.robot_state.is_diff=True
# Express all kitchen geometry in robot planning frame explicitly; no virtual base assumption.
scene=json.load(open(R/'src/mobile_manipulator_gazebo/config/kitchen_scene.json'))
for b in scene['boxes']:
 o=CollisionObject();o.id=b['id'];o.header.frame_id='base_footprint';o.operation=CollisionObject.ADD;o.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,b['size'])))];p=Pose();p.position.x,p.position.y,p.position.z=rb.T@(np.array(b['center'])-base);p.orientation.z=-math.sqrt(.5);p.orientation.w=math.sqrt(.5);o.primitive_poses=[p];r.scene.world.collision_objects.append(o)
# Conservative setup regions contain every later test object's entire swept volume.
# Used only as obstacles for observation, never as a perception/control target.
for name,center,size in [('yellow_observation_keepout',[4.5,4.,.8],[.18,.18,.41]),('blue_observation_keepout',[4.69,3.91,.67],[.20,.20,.15]),('green_observation_keepout',[4.29,4.10,.70],[.17,.20,.21])]:
 o=CollisionObject();o.id=name;o.header.frame_id='base_footprint';o.operation=CollisionObject.ADD;o.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=size)];p=Pose();p.position.x,p.position.y,p.position.z=rb.T@(np.array(center)-base);p.orientation.z=-math.sqrt(.5);p.orientation.w=math.sqrt(.5);o.primitive_poses=[p];r.scene.world.collision_objects.append(o)
assert call(ApplyPlanningScene,'/apply_planning_scene',r).success
g=GetPlanningScene.Request();g.components.components=128;matrix=call(GetPlanningScene,'/get_planning_scene',g).scene.allowed_collision_matrix
for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
 if name not in matrix.entry_names:
  matrix.entry_names.append(name)
  for row in matrix.entry_values:row.enabled.append(False)
  matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
f=matrix.entry_names.index('kitchen_floor')
for name in ['left_wheel_link','right_wheel_link']:
 i=matrix.entry_names.index(name);matrix.entry_values[f].enabled[i]=True;matrix.entry_values[i].enabled[f]=True
r=ApplyPlanningScene.Request();r.scene.is_diff=True;r.scene.robot_state.is_diff=True;r.scene.allowed_collision_matrix=matrix;assert call(ApplyPlanningScene,'/apply_planning_scene',r).success
# These nominal task workspace centers are used only to rank candidate views offline,
# not to generate runtime detection poses. No Gazebo pose subscription exists here.
targets={'yellow_cylinder':([4.5,4.,.8],[.06,.06,.4]),'blue_box':([4.69,3.91,.67],[.1,.1,.14])}
results=[]
grid=list(itertools.product(['dock_ready','grasp_ready'],[-.3,0.,.3],[-.2,0.],[-.35,0.,.35,.7]))+list(itertools.product(['dock_ready'],[-.45,-.3,-.15],[-.25,-.15],[-.55,-.45]))
for family,pan,lift,wrist1 in grid:
 q=np.array([presets[family][x] for x in names]);q[0]+=pan;q[1]+=lift;q[3]+=wrist1;ok,contacts=valid(q);row={'id':len(results),'family':family,'joints':q.tolist(),'state_valid':ok,'contacts':contacts,'visibility':{}}
 if ok:
  req=GetPositionFK.Request();req.header.frame_id='base_footprint';req.robot_state=state(q);req.fk_link_names=['wrist_camera_depth_optical_frame'];a=call(GetPositionFK,'/compute_fk',req);assert a.error_code.val==1;p=a.pose_stamped[0].pose;rc=Rotation.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix();tc=np.array([p.position.x,p.position.y,p.position.z]);row['camera_T_base']={'translation':tc.tolist(),'rotation':rc.tolist()}
  for cls,(center,size) in targets.items():
   corners=np.array([np.array(center)+np.array(sign)*np.array(size)/2 for sign in itertools.product([-1,1],repeat=3)]);b=(corners-base)@rb;cam=(b-tc)@rc;uv=cam[:,:2]/cam[:,2,None]*343.159+[320,240];margin=float(np.min(np.column_stack((uv[:,0],640-uv[:,0],uv[:,1],480-uv[:,1]))));row['visibility'][cls]={'all_corners_in_frame':bool(margin>8 and (cam[:,2]>.12).all()),'pixel_margin':margin,'camera_distance_m':float(np.linalg.norm((np.array(center)-base)@rb-tc)),'uv_bounds':[uv.min(0).tolist(),uv.max(0).tolist()]}
  # Expected image evidence, not an occlusion proof; real RGB-D remains necessary.
  row['score']=sum(300 if v['all_corners_in_frame'] else 0 for v in row['visibility'].values())+sum(max(-300,min(120,v['pixel_margin'])) for v in row['visibility'].values())-float(np.linalg.norm(q-start))*10
 results.append(row);(out/'candidate_states.json').write_text(json.dumps(results,indent=2)+'\n')
# Plan both directions for a bounded shortlist, with collisions enabled.
def plan(a,b):
 r=GetMotionPlan.Request();m=r.motion_plan_request;m.group_name='robot_arm';m.pipeline_id='ompl';m.planner_id='RRTConnectkConfigDefault';m.start_state=state(a);m.allowed_planning_time=2.;m.max_velocity_scaling_factor=.1;m.max_acceleration_scaling_factor=.1;c=Constraints()
 for name,x in zip(names,b):c.joint_constraints.append(JointConstraint(joint_name=name,position=float(x),tolerance_above=.0001,tolerance_below=.0001,weight=1.))
 m.goal_constraints=[c];return call(GetMotionPlan,'/plan_kinematic_path',r).motion_plan_response
selected=[]
for row in sorted([r for r in results if r['state_valid']],key=lambda r:-r['score'])[:10]:
 if selected and min(np.linalg.norm(np.array(row['joints'])-x['joints']) for x in selected)<.12:continue
 a=plan(start,row['joints']);b=plan(row['joints'],start);row['outbound_code']=a.error_code.val;row['return_code']=b.error_code.val
 if a.error_code.val==1 and b.error_code.val==1:
  row['outbound_trajectory']=convert(a.trajectory.joint_trajectory);row['return_trajectory']=convert(b.trajectory.joint_trajectory)
  checked=0;bad=[]
  for label,trajectory in [('outbound',a.trajectory.joint_trajectory),('return',b.trajectory.joint_trajectory)]:
   previous=None
   for point in trajectory.points:
    mapping=dict(zip(trajectory.joint_names,point.positions));q=np.array([mapping[x] for x in names]);steps=1 if previous is None else max(1,int(np.ceil(np.max(abs(q-previous))/.02)))
    for v in np.linspace(q if previous is None else previous,q,steps+1):
     clear,pairs=valid(v);checked+=1
     if not clear:bad.append({'leg':label,'contacts':pairs})
    previous=q
  row['dense_checked_states']=checked;row['dense_invalid']=bad
  if not bad:selected.append(row)
 if len(selected)>=3:break
(out/'selected_views.json').write_text(json.dumps({'start_joints':dict(zip(names,start)),'finger_positions':[.04,.04],'base_map':[4.5,3.18,math.pi/2],'candidates':len(results),'state_valid_count':sum(r['state_valid'] for r in results),'nominal_workspace_for_ranking_only':targets,'no_execution':True,'selected':selected},indent=2)+'\n');print('selected',[(r['id'],r['score']) for r in selected]);n.destroy_node();rclpy.try_shutdown()
