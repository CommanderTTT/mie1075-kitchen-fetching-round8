import os
import json
"""Stage3 isolated fixture: real dynamic robot/MoveIt, no mission auto-trigger."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction,SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share

def setup(context):
 scene=Path(LaunchConfiguration('scene_dir').perform(context));orch=Path(share('pick_place_orchestrator'));gazebo=Path(share('mobile_manipulator_gazebo'));moveit=Path(share('mobile_manipulator_moveit_config'))
 assert json.loads((scene/'manifest.json').read_text()).get('performance',{}).get('profile')=='fast','Use a generated optional fast fixture'
 base=json.loads((scene/'manifest.json').read_text())['robot_spawn']
 return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(orch/'launch/overnight_v3_simulation.launch.py')),launch_arguments={'fast_bridge_config':str(scene/'bridge_config.yaml'),'world':str(scene/'world.sdf'),'robot_file':str(scene/'robot.urdf'),'headless':LaunchConfiguration('headless'),'kitchen_gui_config':('stage3_release_closeup_gui.config' if LaunchConfiguration('release_view').perform(context)=='closeup' else 'stage3_release_gui.config'),'x_pose':str(base[0]),'y_pose':str(base[1]),'z_pose':str(base[2]),'yaw_pose':str(base[5])}.items()),
  Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x','4.5','--y','-3.18','--yaw','-1.5707963267948966','--frame-id','map','--child-frame-id','odom']),
  IncludeLaunchDescription(PythonLaunchDescriptionSource(str(moveit/'launch/move_group.launch.py')),launch_arguments={'use_sim_time':'true','ros2_control_hardware_type':'gz'}.items()),
  Node(package='mobile_manipulator_gazebo',executable='kitchen_environment.py',parameters=[{'use_sim_time':True,'scene_file':str(gazebo/'config/kitchen_scene.json')}]),
  Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=['/world/simple_maze/model/workpiece/link/link/sensor/stage3_contact/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'],remappings=[('/world/simple_maze/model/workpiece/link/link/sensor/stage3_contact/contact','/stage3/contacts')]),
  Node(package='perception_stage2',executable='perception_node',parameters=[{'use_sim_time':True,'capture_dir':LaunchConfiguration('capture_dir')}]),
  IncludeLaunchDescription(PythonLaunchDescriptionSource(str(orch/'launch/stage3_orchestrator.launch.py')),launch_arguments={'tree':LaunchConfiguration('tree')}.items())]
def generate_launch_description():
 return LaunchDescription([DeclareLaunchArgument('scene_dir'),DeclareLaunchArgument('headless',default_value='false'),DeclareLaunchArgument('release_view',default_value='overview',choices=['overview','closeup']),DeclareLaunchArgument('tree',default_value='stage3_plan.xml'),DeclareLaunchArgument('capture_dir',default_value=''),SetEnvironmentVariable('GALLIUM_DRIVER','d3d12'),SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME',os.environ.get('GRASP_ADAPTER','AMD')),OpaqueFunction(function=setup)])
