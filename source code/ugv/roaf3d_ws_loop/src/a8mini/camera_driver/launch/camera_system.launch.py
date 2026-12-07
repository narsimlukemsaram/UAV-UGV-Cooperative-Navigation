from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
import os

def generate_launch_description():
    # 获取工作空间路径
    ws_path = os.path.expanduser('~/roaf3d_ws_loop')
    
    # 配置文件的实际路径
    default_config = os.path.join(ws_path, 'src/a8mini/camera_driver/config/devices.yaml')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'devices_config',
            default_value=default_config,
            description='Path to devices configuration file'
        ),
        Node(
            package='camera_driver',
            executable='gimbal_service_node',
            name='gimbal_service',
            parameters=[{'devices_config_file': LaunchConfiguration('devices_config')}],
            output='screen'
        ),
        Node(
            package='mission_adapter',
            executable='array_to_gimbal_command',
            name='mission_adapter',
            parameters=[{'devices_config_file': LaunchConfiguration('devices_config')}],
            output='screen'
        ),
        Node(
            package='camera_executor',
            executable='camera_executor',
            name='camera_executor',
            parameters=[{'devices_config_file': LaunchConfiguration('devices_config')}],
            output='screen'
        ),
    ])