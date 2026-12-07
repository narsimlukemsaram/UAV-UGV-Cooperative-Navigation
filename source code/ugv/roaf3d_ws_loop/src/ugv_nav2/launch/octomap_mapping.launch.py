from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            output='screen',
            parameters=[{
                'frame_id': 'map',
                'base_frame_id': 'hunter2/base_link',
                'resolution': 0.05,
                'sensor_model.max_range': 20.0,
                'point_cloud_min_z': 0.5,
                'point_cloud_max_z': 2.0,
                'min_x_size': 20.0,
                'min_y_size': 20.0,
            }],
            remappings=[
                ('/cloud_in', '/scan/points')   # 点云topic
            ]
        )
    ])