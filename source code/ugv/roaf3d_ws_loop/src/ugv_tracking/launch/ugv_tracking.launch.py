from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ugv_tracking',
            executable='ugv_tracking_node',
            name='ugv_tracking_node',
            output='screen',
            parameters=[
                {'uav_ugv_mode': False},     # true:空地 false:地
                {'max_speed': 0.75},         # 最大线速度
                {'kp_linear': 1.0},         # 线速度Kp  
                {'kp_angular': 1.0},        # 角速度Kp 
                {'max_steering': 1.5},      # 最大角速度
                {'yaw_tight_tolerance': 3.0},       # 循迹目标角度限制 
                {'yaw_loose_tolerance': 10.0},      # 循迹过程角度容忍限制
                {'tracking_radius': 0.35},          # 
                {'use_fast_planner': True},         # 是否使用避障
                {'rescue_mode': False},             # 空地救援模式
            ]
        )
    ])
