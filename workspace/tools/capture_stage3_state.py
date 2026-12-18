#!/usr/bin/env python3
"""Read-only ROS graph/TF/planning snapshot in an existing task session."""
import argparse,json,os,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('session',type=Path);a=p.parse_args();ROOT=Path(__file__).resolve().parents[1];assert a.session.resolve().is_relative_to(ROOT)
env=json.loads((a.session/'environment.json').read_text());os.environ['ROS_DOMAIN_ID']=env['ROS_DOMAIN_ID'];os.environ['FASTDDS_BUILTIN_TRANSPORTS']='UDPv4';os.environ['ROS_LOG_DIR']=str(a.session/'snapshot_ros');os.environ['ROS_HOME']=str(a.session/'snapshot_home')
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy
from tf2_msgs.msg import TFMessage
from rcl_interfaces.srv import GetParameters
from moveit_msgs.srv import GetPlanningScene,GetPositionFK
from rosidl_runtime_py.convert import message_to_ordereddict as convert
rclpy.init();n=rclpy.create_node('stage3_readonly_snapshot',parameter_overrides=[Parameter('use_sim_time',value=True)]);edges={}
def observe(m,info):
 for t in m.transforms:edges.setdefault(t.header.frame_id+'->'+t.child_frame_id,set()).add(bytes(info.get('publisher_gid',[]) if isinstance(info,dict) else getattr(info,'publisher_gid',[])).hex() or 'unavailable_in_this_rclpy')
n.create_subscription(TFMessage,'/tf',observe,100);n.create_subscription(TFMessage,'/tf_static',observe,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL));start=time.monotonic()
while time.monotonic()-start<3:rclpy.spin_once(n,timeout_sec=.1)
def call(kind,path,request):
 client=n.create_client(kind,path)
 if not client.wait_for_service(timeout_sec=2):return None
 future=client.call_async(request);rclpy.spin_until_future_complete(n,future,timeout_sec=3);return future.result() if future.done() else None
result={'wall':time.monotonic(),'sim':n.get_clock().now().nanoseconds*1e-9,'tf_edge_publisher_gids':{k:list(v) for k,v in edges.items()},'tf_publishers':{topic:[{'node':i.node_name,'namespace':i.node_namespace,'gid':bytes(i.endpoint_gid).hex()} for i in n.get_publishers_info_by_topic(topic)] for topic in ['/tf','/tf_static','/joint_states','/clock']},'parameters':{}}
for name in ['amcl','controller_server','move_group','robot_state_publisher','pick_place_orchestrator_node','kitchen_environment','stage3_laser_docking']:
 request=GetParameters.Request();request.names=['use_sim_time'];response=call(GetParameters,'/'+name+'/get_parameters',request);result['parameters'][name]=convert(response) if response else None
request=GetPlanningScene.Request();request.components.components=1023;scene=call(GetPlanningScene,'/get_planning_scene',request)
if scene:
 result['planning_scene']=convert(scene)
 fk=GetPositionFK.Request();fk.header.frame_id='base_footprint';fk.robot_state=scene.scene.robot_state;fk.fk_link_names=['ur5e_tool0','base_link'];response=call(GetPositionFK,'/compute_fk',fk);result['current_fk']=convert(response) if response else None
(a.session/('state_snapshot_'+str(time.monotonic_ns())+'.json')).write_text(json.dumps(result,indent=2));print('snapshot captured',result['sim']);n.destroy_node();rclpy.try_shutdown()
