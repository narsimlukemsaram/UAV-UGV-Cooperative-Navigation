from http.server import executable
import os
from struct import pack
from  ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from launch_ros.actions import PushRosNamespace
import launch_ros.actions
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
   
    aruco_tracking = Node(
        package='aruco_tracking',
        executable='aruco_tarcking_node',
        parameters=[
            { 
                'P' : 1.8,
                'I' : 0.0,#0.1 
                'D' : 2.5,#5.0,
                'Integral_sum' : 3.0,           #积分项限幅 
                'Fall_speed' : 0.25,            #下降速度 m/s
                'yaw_p' : 1.3,                  #角速度P rad/s
                'camera_time' : 5.0,            #拍照等待时长 s
                'over_time_s' : 7.0,            #二维码识别超时阈值 s
                'max_vel_abs' : 1.0,            #最大速度 m/s  
                'norm_fly_height' : 1.0,        #起飞高度 m
                'Fall_yaw_p' : 1.0,             #降落模式角速度P rad/s
                'Fall_yaw_angle' : 15.0,        #降落模式角度限定
                'tracking_radius' : 0.38,       #循迹跑点的判定半径
                'tracking_angle' : 45.0,        #循迹的角度限定 
                'big_mark_distance_y' : 0.05,       #大码的距离         大机巢：-0.28413 小机巢：-0.18744
                'big_mark_distance_z' : -0.171112,      #大码的距离         大机巢：-0.151112 小机巢：-0.0034772
                'small_mark_distance' : -0.10595,       #小码的距离
                'debug_mode' : 0.0,                     #调试模式 弃用
                'landing_search_height' : 1.5,          #追踪小车寻找二维码的高度
                'tracking_mode' : 1.0,                  #飞行模式 0.0无避障 1.0 有避障
                'uav_ugv_mode' : 0.00,                    #空地模式 0.0 只有飞机 1.0 空地  
                'low_battery' : 10.0                    #低电量模式阈值
            },
        ],

    )

    return LaunchDescription([
        aruco_tracking,
    ])
