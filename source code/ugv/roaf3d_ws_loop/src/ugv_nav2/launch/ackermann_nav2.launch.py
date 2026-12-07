import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='False',
        description='Flag to enable use_sim_time'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='False',
        description='Flag to enable RViz'
    )

    use_localization_arg = DeclareLaunchArgument(
        'use_localization', default_value='False',
        description='Flag to enable localization'
    )

    map_arg = DeclareLaunchArgument(
        'map', default_value='',
        description='Path to the map file'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    use_rviz = LaunchConfiguration('use_rviz')

    use_localization = LaunchConfiguration('use_localization')

    map_file = LaunchConfiguration('map')

    nav2_navigation_launch_path = os.path.join(
        get_package_share_directory('ugv_nav2'),
        'launch',
        'navigation_launch.py'
    )

    localization_launch_path = os.path.join(
        get_package_share_directory('ugv_nav2'),
        'launch',
        'localization_launch.py'
    )

    navigation_params_path = os.path.join(
        get_package_share_directory('ugv_nav2'),
        'config',
        'ackermann_nav2.yaml'
    )

    localization_params_path = os.path.join(
        get_package_share_directory('ugv_nav2'),
        'config',
        'ackermann_nav2_localization.yaml'
    )

    rviz_config_path = os.path.join(
        get_package_share_directory('ugv_nav2'),
        'rviz',
        'ackermann_nav2.rviz'
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_navigation_launch_path),
        condition=IfCondition(PythonExpression(['not ', use_localization])),
        launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': navigation_params_path,
        }.items()
    )

    navigation_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_navigation_launch_path),
        condition=IfCondition(use_localization),
        launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': localization_params_path,
        }.items()
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch_path),
        condition=IfCondition(use_localization),
        launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': localization_params_path,
                'map': map_file,
        }.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(use_rviz)
    )

    static_transform_publisher_node1 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        output='screen',
        arguments=['0', '0', '0.0', '0', '0', '0', 'map', 'odom_ugv']
    )

    static_transform_publisher_node2 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='body_to_base_link',
        output='screen',
        arguments=['-0.6', '0', '-0.0', '0', '0', '0', 'body_ugv', 'base_link_ugv']
    )

    launchDescriptionObject = LaunchDescription()

    launchDescriptionObject.add_action(sim_time_arg)
    launchDescriptionObject.add_action(use_rviz_arg)
    launchDescriptionObject.add_action(use_localization_arg)
    launchDescriptionObject.add_action(map_arg)
    launchDescriptionObject.add_action(navigation_launch)
    launchDescriptionObject.add_action(navigation_localization_launch)
    launchDescriptionObject.add_action(localization_launch)
    launchDescriptionObject.add_action(rviz_node)
    launchDescriptionObject.add_action(static_transform_publisher_node1)
    launchDescriptionObject.add_action(static_transform_publisher_node2)

    return launchDescriptionObject
