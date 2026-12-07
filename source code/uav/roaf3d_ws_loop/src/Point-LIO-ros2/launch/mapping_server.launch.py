from launch import LaunchDescription
from launch.actions import GroupAction, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare the RViz argument
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Flag to launch RViz.')

    # Node parameters, including those from the YAML configuration file
    laser_mapping_params = [
        PathJoinSubstitution([
            FindPackageShare('point_lio'),
            'config', 'server.yaml'
        ]),
        {
            'use_imu_as_input': False,  # Change to True to use IMU as input of Point-LIO
            'prop_at_freq_of_imu': True,
            'check_satu': True,
            'init_map_size': 2000,      # 2025/4/3 从10改成了2000
            'point_filter_num': 3,  # Options: 1, 3
            'space_down_sample': True,
            #'ivox_nearby_type': 6,   # Options: 0, 6, 18, 26
            "cube_side_length": 2000.0,
            'runtime_pos_log_enable': True,  # Option: True
        }
    ]

    # Node definition for laserMapping with Point-LIO
    laser_mapping_node = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=laser_mapping_params,
        remappings=[
            ('/out/odom', '/mavros/odometry/out')
        ]
        # prefix='gdb -ex run --args'
    )

    # Conditional RViz node launch
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('point_lio'),
            'rviz_cfg', 'loam_livox.rviz'
        ])],
        condition=IfCondition(LaunchConfiguration('rviz')),
        prefix='nice'
    )

    static_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        arguments=[
            '0', '0', '0',     # x y z
            '0', '0', '0',     # roll pitch yaw
            'map',
            'odom'
        ],
        output='screen'
    )

    static_world_to_map = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_world_to_map',
        arguments=[
            '0', '0', '0',     # x y z
            '0', '0', '0',     # roll pitch yaw
            'world',
            'map'
        ],
        output='screen'
    )

    static_base_link_to_body = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_base_link_to_body',
        arguments=[
            '0', '0', '0',     # x y z
            '0', '0', '0',     # roll pitch yaw
            'base_link',
            'body'
        ],
        output='screen'
    )



    # Assemble the launch description
    ld = LaunchDescription([
        rviz_arg,
        laser_mapping_node,
        static_map_to_odom,
        static_world_to_map,
        static_base_link_to_body,
        GroupAction(
            actions=[rviz_node],
            condition=IfCondition(LaunchConfiguration('rviz'))
        ),
    ])

    return ld
