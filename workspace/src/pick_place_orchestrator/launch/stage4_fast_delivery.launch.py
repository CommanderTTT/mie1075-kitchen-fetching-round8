"""Targeted integrated fixture; original mission launch remains unchanged."""
from pathlib import Path
import os
import json
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction,SetEnvironmentVariable,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share
from moveit_configs_utils import MoveItConfigsBuilder

def setup(context):
 scene=Path(LaunchConfiguration('scene_dir').perform(context));orch=Path(share('pick_place_orchestrator'));gazebo=Path(share('mobile_manipulator_gazebo'));moveit=Path(share('mobile_manipulator_moveit_config'));nav=Path(share('mobile_manipulator_nav'));manifest=json.loads((scene/'manifest.json').read_text());base=manifest['robot_spawn']
 assert manifest.get('performance',{}).get('profile')=='fast','Use a generated optional fast fixture'
 transport=[float(j.get('value')) for j in ET.parse(moveit/'config/mobile_manipulator.srdf').find("group_state[@name='stage3_transport']")]
 configs=MoveItConfigsBuilder('mobile_manipulator',package_name='mobile_manipulator_moveit_config').robot_description(file_path=str(moveit/'config/mobile_manipulator.urdf.xacro'),mappings={'ros2_control_hardware_type':'gz'}).to_moveit_configs()
 return [Node(package='nav2_map_server',executable='map_server',name='localization_map_server',parameters=[{'use_sim_time':True,'yaml_filename':str(gazebo/'config/stage3_localization.yaml')}],remappings=[('map','localization_map')]),Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_laser_map',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['localization_map_server']}]),Node(package='perception_stage2',executable='docking_node',parameters=[{'use_sim_time':True,'analytic_scan_jacobian':manifest.get('performance',{}).get('analytic_scan_jacobian',False),'reject_regressive_joint_states':True,'tf_wait_timeout':.1,'retry_unavailable_scan_tf':True,'require_stationary_start':True,'transport_joints':transport,'scene_file':str(gazebo/'config/kitchen_scene.json'),'evidence_dir':os.environ.get('GRASP_EVIDENCE','')}]),IncludeLaunchDescription(PythonLaunchDescriptionSource(str(orch/'launch/stage4_fast_simulation.launch.py')),launch_arguments={'fast_bridge_config':str(scene/'bridge_config.yaml'),'world':str(scene/'world.sdf'),'robot_file':str(scene/'robot.urdf'),'headless':LaunchConfiguration('headless').perform(context),'x_pose':str(base[0]),'y_pose':str(base[1]),'z_pose':str(base[2]),'yaw_pose':str(base[5])}.items()),
  TimerAction(period=12.,actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch/navigation.launch.py')),launch_arguments={'use_sim_time':'true','use_rviz':'false','map':str(gazebo/'config/kitchen_stage1.yaml'),'params_file':str(scene/'nav2_params.yaml'),'amcl_map_topic':'localization_map','transport_joints':str(transport)}.items())]),
  IncludeLaunchDescription(PythonLaunchDescriptionSource(str(moveit/'launch/move_group.launch.py')),launch_arguments={'use_sim_time':'true','ros2_control_hardware_type':'gz'}.items()),
  Node(package='base_placement_optimizer',executable='optimizer_node_exe',name='base_placement_optimizer',parameters=[configs.to_dict(),{'reach_radius':.82,'angular_samples':24,'ik_timeout':.050,'use_sim_time':True}]),
  Node(package='mobile_manipulator_gazebo',executable='kitchen_environment.py',parameters=[{'use_sim_time':True,'scene_file':str(gazebo/'config/kitchen_scene.json')}]),
  Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=['/world/simple_maze/model/workpiece/link/link/sensor/stage3_contact/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'],remappings=[('/world/simple_maze/model/workpiece/link/link/sensor/stage3_contact/contact','/stage3/contacts')]),
  Node(package='perception_stage2',executable='perception_node',prefix=manifest.get('python_prefix',''),parameters=[{'use_sim_time':True,'capture_dir':LaunchConfiguration('capture_dir'),'method':manifest['method'],'weights':manifest.get('weights','')}]),
  IncludeLaunchDescription(PythonLaunchDescriptionSource(str(orch/'launch/stage3_orchestrator.launch.py')),launch_arguments={'tree':LaunchConfiguration('tree')}.items())]
def generate_launch_description():
 return LaunchDescription([DeclareLaunchArgument('scene_dir'),DeclareLaunchArgument('headless',default_value='true',choices=['true','false']),DeclareLaunchArgument('tree',default_value='stage3_delivery.xml'),DeclareLaunchArgument('capture_dir',default_value=''),SetEnvironmentVariable('GALLIUM_DRIVER','d3d12'),SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME',os.environ.get('GRASP_ADAPTER','AMD')),OpaqueFunction(function=setup)])
