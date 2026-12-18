"""Optional real dynamic wrist-view trial, no navigation or mission/orchestrator."""
import os,json
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction,SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share

def setup(context):
 scene=Path(LaunchConfiguration('scene_dir').perform(context));orch=Path(share('pick_place_orchestrator'));moveit=Path(share('mobile_manipulator_moveit_config'));gazebo=Path(share('mobile_manipulator_gazebo'));cfg=scene/'collision_scene.json'
 return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(orch/'launch/stage3_simulation.launch.py')),launch_arguments={'world':str(scene/'world.sdf'),'robot_file':str(scene/'robot.urdf'),'headless':LaunchConfiguration('headless'),'x_pose':'4.5','y_pose':'3.18','z_pose':'.15','yaw_pose':'1.5707963267948966'}.items()),
 Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x','4.5','--y','3.18','--yaw','1.5707963267948966','--frame-id','map','--child-frame-id','odom']),
 IncludeLaunchDescription(PythonLaunchDescriptionSource(str(moveit/'launch/move_group.launch.py')),launch_arguments={'use_sim_time':'true','ros2_control_hardware_type':'gz'}.items()),
 Node(package='mobile_manipulator_gazebo',executable='kitchen_environment.py',parameters=[{'use_sim_time':True,'scene_file':str(cfg)}]),
 Node(package='perception_stage2',executable='perception_node',parameters=[{'use_sim_time':True,'method':'class_color','capture_dir':LaunchConfiguration('capture_dir')}])]
def generate_launch_description():
 return LaunchDescription([DeclareLaunchArgument('scene_dir'),DeclareLaunchArgument('headless',default_value='true'),DeclareLaunchArgument('capture_dir',default_value=''),DeclareLaunchArgument('tree',default_value='unused'),DeclareLaunchArgument('mode',default_value='unused'),DeclareLaunchArgument('release_view',default_value='unused'),SetEnvironmentVariable('GALLIUM_DRIVER','d3d12'),SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME',os.environ.get('GRASP_ADAPTER','NVIDIA')),OpaqueFunction(function=setup)])
