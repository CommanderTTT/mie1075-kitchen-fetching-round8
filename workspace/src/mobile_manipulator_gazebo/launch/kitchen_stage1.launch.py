"""Kitchen observation stack. Deliberately contains no mission trigger or executor."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, LogInfo, OpaqueFunction, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def select_assets(context):
    # Enhanced assets are opt-in and require a coherent, already-validated trio.
    import json, hashlib
    from pathlib import Path
    mode = LaunchConfiguration('asset_mode').perform(context)
    share = Path(get_package_share_directory('mobile_manipulator_gazebo'))
    world = str(share/'worlds/kitchen_stage1.sdf')
    map_file = str(share/'config/kitchen_stage1.yaml')
    scene = str(share/'config/kitchen_scene.json')
    active = 'procedural'
    descriptor = os.environ.get('MIE1075_PARTNET_SCENE', '')
    if mode != 'procedural' and descriptor:
        try:
            spec = json.loads(Path(descriptor).read_text())
            assert spec['validation_status'] == 'verified'
            for key in ['world', 'map', 'scene']:
                assert hashlib.sha256(Path(spec[key]).read_bytes()).hexdigest() == spec[key+'_sha256']
            world, map_file, scene = spec['world'], spec['map'], spec['scene']
            active = 'partnet (authorized local files)'
        except (OSError, ValueError, KeyError, AssertionError):
            active = 'procedural (unavailable/unvalidated PartNet descriptor)'
    elif mode != 'procedural':
        active = 'procedural (PartNet access/assets unavailable)'
    return [SetLaunchConfiguration('selected_world', world),
            SetLaunchConfiguration('selected_map', map_file),
            SetLaunchConfiguration('selected_scene', scene),
            LogInfo(msg='Kitchen asset mode: '+active)]


def generate_launch_description():
    gazebo = get_package_share_directory('mobile_manipulator_gazebo')
    nav = get_package_share_directory('mobile_manipulator_nav')
    moveit = get_package_share_directory('mobile_manipulator_moveit_config')
    return LaunchDescription([
        DeclareLaunchArgument('asset_mode', default_value='procedural', choices=['procedural', 'auto', 'partnet']),
        DeclareLaunchArgument('view', default_value='oblique', choices=['oblique', 'overhead']),
        OpaqueFunction(function=select_assets),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        # Observation only, including when a caller tries to enable a mission.
        DeclareLaunchArgument('auto_start', default_value='false', choices=['false']),
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'd3d12'),
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'AMD'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo, 'launch', 'kitchen_bringup.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('selected_world'),
                'map': LaunchConfiguration('selected_map'),
                'params_file': os.path.join(nav, 'config', 'nav2_params.yaml'),
                'x_pose': '-4.0', 'y_pose': '0.0', 'z_pose': '0.15',
                'use_sim_time': 'true',
                'headless': LaunchConfiguration('headless'),
                'use_rviz': LaunchConfiguration('use_rviz'),
                'kitchen_gui_config': PythonExpression(["'kitchen_overhead_gui.config' if '", LaunchConfiguration('view'), "' == 'overhead' else 'kitchen_gui.config'"]),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(moveit, 'launch', 'move_group.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'ros2_control_hardware_type': 'gz'}.items()),
        Node(package='mobile_manipulator_gazebo', executable='kitchen_environment.py',
             name='kitchen_environment', output='screen',
             parameters=[{'use_sim_time': True,
                          'scene_file': LaunchConfiguration('selected_scene')}]),
    ])
