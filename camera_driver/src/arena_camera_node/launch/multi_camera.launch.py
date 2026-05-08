#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import SetEnvironmentVariable

SetEnvironmentVariable('LD_LIBRARY_PATH', '/home/urban/pinctrl/lucid_arena_sdk_api/ArenaSDK_Linux_x64/Metavision/lib:'+os.environ.get('LD_LIBRARY_PATH', ''))

def generate_launch_description():
    # Get the package directory
    pkg_dir = get_package_share_directory('urban_camera_node')
    
    # Default config file path
    default_config_file = os.path.join(pkg_dir, 'config', 'camera_params.yaml')
    
    # Declare launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config_file,
        description='Full path to camera configuration YAML file'
    )
    
    # Create the node
    urban_camera_node = Node(
        package='urban_camera_node',
        executable='start',
        name='urban_camera_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
        emulate_tty=True,
    )
    
    return LaunchDescription([
        config_file_arg,
        urban_camera_node,
    ])
