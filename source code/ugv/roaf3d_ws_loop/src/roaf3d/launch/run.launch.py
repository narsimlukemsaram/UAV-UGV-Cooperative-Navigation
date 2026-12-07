#! /usr/bin/python3

import multiprocessing
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch.actions import DeclareLaunchArgument, LogInfo


def decl_args():
    return [
        DeclareLaunchArgument("sub_livox_topic_name",
                              default_value="/livox/lidar"),
        DeclareLaunchArgument("sub_pointcloud2_topic_name",
                              default_value="sub/pc2"),
        DeclareLaunchArgument("sub_imu_topic_name", default_value="/livox/imu"),
        DeclareLaunchArgument("cfg_file", default_value="mid360/indoor.yaml"),
        DeclareLaunchArgument("log_level", default_value="info")
    ]


def get_topic_remappings():
    sub_lvx = LaunchConfiguration("sub_livox_topic_name")
    sub_pc2 = LaunchConfiguration("sub_pointcloud2_topic_name")
    sub_imu = LaunchConfiguration("sub_imu_topic_name")
    return [
        ("/sub/livox", sub_lvx),
        ("/sub/pc2", sub_pc2),
        ("/sub/imu", sub_imu)
    ]


def get_cfg_file():
    return [
        PathJoinSubstitution([
            FindPackageShare("roaf3d"),
            "cfg", LaunchConfiguration("cfg_file")]),
        {"odoba.parallel_threads_num": multiprocessing.cpu_count() - 2}
    ]


def generate_launch_description():
    desc = []
    desc += decl_args()
    desc.append(Node(
        package="roaf3d",
        executable="roaf3d",
        name="odom_li",
        remappings=get_topic_remappings(),
        parameters=get_cfg_file(),
        arguments=['--ros-args', '--log-level', ['odom_li:=', LaunchConfiguration('log_level')]]
        # emulate_tty=True
    ))
    return LaunchDescription(desc)
