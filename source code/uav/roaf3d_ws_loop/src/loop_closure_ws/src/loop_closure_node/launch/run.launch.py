#! /usr/bin/python3

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch.actions import DeclareLaunchArgument, LogInfo
from ament_index_python.packages import get_package_share_directory

def decl_args():
    return [
        DeclareLaunchArgument("cfg_file", default_value="default.yaml"),
    ]

def get_cfg_file():
    return [
        PathJoinSubstitution([
            FindPackageShare("loop_closure_node"),
            "config", LaunchConfiguration("cfg_file")]),
    ]

def generate_launch_description():
    #rviz_path = os.path.join(get_package_share_directory("loop_closure_node"), 'launch/rviz.rviz')
    desc = []
    desc += decl_args()
    desc.append(Node(
        package="loop_closure_node",
        executable="loop_closure_node",
        name="loop_closure_node",
        parameters=get_cfg_file(),
        output="screen"
        # emulate_tty=True
    ))
    #desc.append(Node(
    #    package="rviz2",
    #    executable="rviz2",
    #    name="rviz2",
    #    arguments=["-d", rviz_path]
    #))
    return LaunchDescription(desc)
