"""Opt-in class parameters; original orchestrator launch/default unchanged."""
from pathlib import Path
import json
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def setup(context):
 from perception_stage2.kitchen_registry import object_spec,REGISTRY
 cls=LaunchConfiguration('target_class').perform(context);spec=object_spec(cls);share=Path(get_package_share_directory('pick_place_orchestrator'));config=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(mappings={'ros2_control_hardware_type':'gz'}).to_moveit_configs()
 height=LaunchConfiguration('grasp_height').perform(context);height=float(height) if height else (spec['top_tcp_offset_m'] if LaunchConfiguration('grasp_style').perform(context)=='top' else spec['grasp_height_offset'])
 if LaunchConfiguration('grasp_style').perform(context)=='side':assert spec['grasp_band_from_bottom'][0]<=spec['height']/2+height<=spec['grasp_band_from_bottom'][1]
 extra={}
 for name,arg in [('kitchen_release_seed','release_seed'),('kitchen_transport_joints','loaded_joints')]:
  values=json.loads(LaunchConfiguration(arg).perform(context))
  if values:
   assert len(values)==6 and all(isinstance(v,(int,float)) for v in values)
   extra[name]=[float(v) for v in values]
 return [Node(package='pick_place_orchestrator',executable='orchestrator_node',name='pick_place_orchestrator_node',output='screen',parameters=[config.to_dict(),{'use_sim_time':True,'bt_xml_path':str(share/'behavior_trees'/LaunchConfiguration('tree').perform(context)),'stage3_capture_trajectories':True,'verify_native_quintic':True,'bypass_visual_servo':False,'kitchen_objects_enabled':True,'kitchen_initial_detector':('yolo11' if LaunchConfiguration('staged_detector').perform(context)=='true' else ('baseline' if cls in ['tea_box','mustard_bottle'] else '')),'kitchen_close_detector':('baseline' if LaunchConfiguration('staged_detector').perform(context)=='true' or cls in ['tea_box','mustard_bottle'] else ''),'kitchen_collision_parts_json':ParameterValue(json.dumps(spec['parts']) if LaunchConfiguration('precise_collision').perform(context)=='true' else '',value_type=str),'kitchen_target_class':cls,'kitchen_payload_shape':spec.get('shape','cylinder'),'kitchen_payload_width':spec.get('width',.05),'kitchen_payload_depth':spec.get('depth',.04),'kitchen_payload_height':spec['height'],'kitchen_payload_radius':spec['radius'],'kitchen_supported_center':(REGISTRY['support_z_m'] if LaunchConfiguration('tree').perform(context)=='kitchen_objects_local.xml' else REGISTRY['container_floor_z_m'])+spec['height']/2,'kitchen_grasp_style':LaunchConfiguration('grasp_style'),'kitchen_grasp_height':height,**extra,'kitchen_transport_planner':LaunchConfiguration('loaded_planner'),'kitchen_require_upright_payload':LaunchConfiguration('upright_payload').perform(context)=='true','kitchen_closing_position':spec['closing_position']}])]
def generate_launch_description():return LaunchDescription([DeclareLaunchArgument('upright_payload',default_value='false',choices=['true','false']),DeclareLaunchArgument('release_seed',default_value='[]'),DeclareLaunchArgument('precise_collision',default_value='false',choices=['true','false']),DeclareLaunchArgument('grasp_height',default_value=''),DeclareLaunchArgument('loaded_joints',default_value='[]'),DeclareLaunchArgument('loaded_planner',default_value='PTP',choices=['PTP','LIN']),DeclareLaunchArgument('grasp_style',default_value='side',choices=['side','top']),DeclareLaunchArgument('staged_detector',default_value='false',choices=['true','false']),DeclareLaunchArgument('target_class',choices=['mustard_bottle','salt_jar','tea_box']),DeclareLaunchArgument('tree',default_value='kitchen_objects_full.xml',choices=['kitchen_objects_full.xml','kitchen_objects_pick.xml','kitchen_objects_local.xml','kitchen_objects_transport.xml','kitchen_objects_place_top.xml','kitchen_objects_loaded_transport.xml','kitchen_objects_loaded_navigation.xml','kitchen_objects_loaded_clearance.xml','kitchen_objects_place_side.xml','kitchen_objects_loaded_full_v2.xml','kitchen_objects_three_local_delivery.xml','kitchen_objects_three_full.xml','kitchen_objects_three_pick.xml','kitchen_objects_three_transport.xml','three_object_navigation_probe.xml']),OpaqueFunction(function=setup)])
