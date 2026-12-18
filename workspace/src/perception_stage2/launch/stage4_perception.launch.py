"""Static observation only: no navigation, MoveIt, controllers or mission nodes."""
from pathlib import Path
import json,os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,IncludeLaunchDescription,SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share

def setup(context):
    folder=Path(LaunchConfiguration('scene_dir').perform(context)).resolve();manifest=json.loads((folder/'manifest.json').read_text());robot=(folder/'robot.urdf').read_text()
    spawn=manifest['observation_spawn']
    resources=':'.join(str(Path(share(p)).parent) for p in ['mobile_manipulator_description','mir_description','ur_description'])
    return [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',resources),
      IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':'-r -s '+str(folder/'world.sdf'),'on_exit_shutdown':'true'}.items()),
      Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':robot,'use_sim_time':True}]),
      Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x',str(spawn[0]),'--y',str(spawn[1]),'--z',str(spawn[2]),'--frame-id','world','--child-frame-id','base_footprint']),
      Node(package='ros_gz_sim',executable='create',arguments=['-name','mobile_manipulator','-topic','/robot_description','-x',str(spawn[0]),'-y',str(spawn[1]),'-z',str(spawn[2])]),
      Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock','/wrist_camera/image@sensor_msgs/msg/Image[gz.msgs.Image','/wrist_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image','/wrist_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']),
      Node(package='perception_stage2',executable='perception_node',prefix=LaunchConfiguration('python_prefix'),parameters=[{'use_sim_time':True,'target_class':LaunchConfiguration('target_class'),'method':LaunchConfiguration('method'),'weights':LaunchConfiguration('weights'),'capture_dir':LaunchConfiguration('capture_dir')}])]

def generate_launch_description():
 return LaunchDescription([DeclareLaunchArgument('scene_dir'),DeclareLaunchArgument('target_class',default_value='yellow_cylinder'),DeclareLaunchArgument('method',default_value='baseline'),DeclareLaunchArgument('python_prefix',default_value=''),DeclareLaunchArgument('weights',default_value=''),DeclareLaunchArgument('capture_dir',default_value=''),SetEnvironmentVariable('GALLIUM_DRIVER','d3d12'),SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME',os.environ.get('PERCEPTION_ADAPTER','NVIDIA')),OpaqueFunction(function=setup)])
