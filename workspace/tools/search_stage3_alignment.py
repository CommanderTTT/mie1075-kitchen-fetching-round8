#!/usr/bin/env python3
"""Reproducible MoveIt-only geometry sweep; physical stability is NOT inferred."""
import os,json,itertools,math,xml.etree.ElementTree as E
from pathlib import Path
import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose,TransformStamped
from tf2_ros import StaticTransformBroadcaster
from moveit_msgs.srv import ApplyPlanningScene,GetPositionIK,GetPlanningScene,GetStateValidity,GetPositionFK,GetStateValidity,GetPositionFK
from moveit_msgs.msg import CollisionObject,AttachedCollisionObject,AllowedCollisionEntry
from shape_msgs.msg import SolidPrimitive
ROOT=Path(__file__).resolve().parents[1];out=Path(os.environ['PLACE_PROBE_OUTPUT']);rclpy.init();n=rclpy.create_node('alignment_search');pub=n.create_publisher(JointState,'/joint_states',10);tf=StaticTransformBroadcaster(n)
names=['ur5e_'+x+'_joint' for x in ['shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3']];srdf=E.parse(ROOT/'src/mobile_manipulator_moveit_config/config/mobile_manipulator.srdf');qpick=[float(x.get('value')) for x in srdf.find("group_state[@name='grasp_ready']")];qplace=[float(x.get('value')) for x in srdf.find("group_state[@name='place_ready']")];values=qpick;hand=.04
n.create_timer(.05,lambda:pub.publish(JointState(header=__import__('std_msgs.msg',fromlist=['Header']).Header(stamp=n.get_clock().now().to_msg()),name=names+['finger_left_joint','finger_right_joint'],position=values+[hand,hand])))
def call(kind,name,request):
 c=n.create_client(kind,name);assert c.wait_for_service(timeout_sec=10);f=c.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.done();return f.result()
rows={};data=json.loads((ROOT/'src/mobile_manipulator_gazebo/config/kitchen_scene.json').read_text())
for mode,base,yaw in [x for x in [('pickup',[4.5,3.18],math.pi/2),('delivery',[4.5,-3.18],-math.pi/2)] if x[0]==os.environ.get('ALIGN_SEARCH_MODE','pickup')]:
 values=qpick if mode=='pickup' else list(json.loads((ROOT/'tools/data/stage3_release_fixture.json').read_text())['joints'].values())[:6];hand=.04 if mode=='pickup' else .025
 t=TransformStamped();t.header.stamp=n.get_clock().now().to_msg();t.header.frame_id='map';t.child_frame_id='base_footprint';t.transform.translation.x,t.transform.translation.y=base;t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);tf.sendTransform(t)
 for _ in range(10):rclpy.spin_once(n,timeout_sec=.05)
 for h,d,yaw_offset in itertools.product([.08,.10,.12],[.030,.035,.040],[-.05,0.,.05]):
  req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
  fixed=TransformStamped();fixed.header.frame_id='base_footprint';fixed.child_frame_id='map';fixed.transform.translation.x=-math.cos(yaw)*base[0]-math.sin(yaw)*base[1];fixed.transform.translation.y=math.sin(yaw)*base[0]-math.cos(yaw)*base[1];fixed.transform.rotation.z=-math.sin(yaw/2);fixed.transform.rotation.w=math.cos(yaw/2);req.scene.fixed_frame_transforms=[fixed]
  for box in data['boxes']:
   o=CollisionObject();o.id=box['id'];o.header.frame_id='map';o.operation=CollisionObject.ADD;o.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,box['size'])))];p=Pose();p.position.x,p.position.y,p.position.z=map(float,box['center']);p.orientation.w=1.;o.primitive_poses=[p];req.scene.world.collision_objects.append(o)
  req.scene.robot_state.joint_state.name=names+['finger_left_joint','finger_right_joint'];req.scene.robot_state.joint_state.position=values+[hand,hand]
  if mode=='delivery':
   a=AttachedCollisionObject();a.link_name='ur5e_tool0';a.object.id='target_payload';a.object.header.frame_id='ur5e_tool0';a.object.operation=CollisionObject.ADD;a.object.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[.4,.03])];p=Pose();p.position.x=h;p.position.z=d;p.orientation.y=math.sqrt(.5);p.orientation.w=math.sqrt(.5);a.object.primitive_poses=[p];a.touch_links=['finger_left','finger_right','ur5e_tool0','ur5e_flange','ur5e_wrist_3_link'];req.scene.robot_state.attached_collision_objects=[a]
  g=GetPlanningScene.Request();g.components.components=128;matrix=call(GetPlanningScene,'/get_planning_scene',g).scene.allowed_collision_matrix
  for name in ['kitchen_floor','left_wheel_link','right_wheel_link']:
   if name not in matrix.entry_names:
    matrix.entry_names.append(name)
    for item in matrix.entry_values:item.enabled.append(False)
    matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
  floor=matrix.entry_names.index('kitchen_floor')
  for name in ['left_wheel_link','right_wheel_link']:
   wheel=matrix.entry_names.index(name);matrix.entry_values[floor].enabled[wheel]=True;matrix.entry_values[wheel].enabled[floor]=True
  req.scene.allowed_collision_matrix=matrix;assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
  ik=GetPositionIK.Request();ik.ik_request.group_name='robot_arm';ik.ik_request.ik_link_name='ur5e_tool0';ik.ik_request.avoid_collisions=True;ik.ik_request.robot_state=req.scene.robot_state;ik.ik_request.timeout.nanosec=100000000;ik.ik_request.pose_stamped.header.frame_id='map';p=ik.ik_request.pose_stamped.pose;angle=yaw+yaw_offset
  if mode=='pickup':p.position.x=4.441-d*math.cos(angle);p.position.y=4.041-d*math.sin(angle);p.position.z=.80+h
  else:p.position.x=4.5;p.position.y=-4.;p.position.z=.585+h
  p.orientation.x=-math.sqrt(.5)*math.sin(angle/2);p.orientation.y=math.sqrt(.5)*math.cos(angle/2);p.orientation.z=math.sqrt(.5)*math.sin(angle/2);p.orientation.w=math.sqrt(.5)*math.cos(angle/2)
  if mode=='delivery' and h==.1 and d==.035 and yaw_offset==0.:
   check=GetStateValidity.Request();check.robot_state=req.scene.robot_state;vr=call(GetStateValidity,'/check_state_validity',check)
   fk=GetPositionFK.Request();fk.header.frame_id='map';fk.robot_state=req.scene.robot_state;fk.fk_link_names=['ur5e_tool0'];fr=call(GetPositionFK,'/compute_fk',fk)
   from rosidl_runtime_py.convert import message_to_ordereddict
   (out/'delivery_seed_diagnostic.json').write_text(json.dumps({'valid':vr.valid,'contacts':[{'pair':[c.contact_body_1,c.contact_body_2],'depth':c.depth} for c in vr.contacts],'fk':message_to_ordereddict(fr),'target':message_to_ordereddict(ik.ik_request.pose_stamped),'state':message_to_ordereddict(req.scene.robot_state)},indent=2))
  result=call(GetPositionIK,'/compute_ik',ik);key=(h,d,yaw_offset);rows.setdefault(key,dict(height=h,depth=d,yaw_offset=yaw_offset))[mode+'_ik_code']=result.error_code.val
ranked=[]
for row in rows.values():
 for closing in [.0235,.0240,.0245]:
  r=dict(row,closing=closing,nominal_total_preload_m=.05-2*closing,physics_tested=False);r['geometry_feasible']=r.get('pickup_ik_code',1)==1 and r.get('delivery_ik_code',1)==1;r['score']=(100 if r['geometry_feasible'] else 0)-1000*abs(r['height']-.1)-500*abs(r['depth']-.035)-20*abs(r['yaw_offset'])-1000*abs(closing-.0245);ranked.append(r)
ranked.sort(key=lambda x:-x['score']);(out/'candidates.json').write_text(json.dumps({'ground_truth_for_control':False,'upright_class_prior_only':True,'candidates':ranked},indent=2));print('feasible',sum(x['geometry_feasible'] for x in ranked),'of',len(ranked),'best',ranked[:3]);n.destroy_node();rclpy.try_shutdown()
