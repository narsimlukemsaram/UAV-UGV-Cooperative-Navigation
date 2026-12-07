#!/bin/bash
workspace_name="roaf3d_ws_loop"

basepath=$(cd `dirname $0`; pwd)
cd $basepath

source ./install/setup.bash

cd $basepath
ros2 launch laser_copilot_bringup livox_driver.launch.py twd:=down &
sleep 1
ros2 launch roaf3d run.launch.py cfg_file:=mid360/outdoor.yaml &
sleep 1
ros2 launch mavros px4.launch  &

# 指定保存包的基础路径
BASE_PATH="/home/khadas/bag/roaf3d"

# 生成一个包含日期和时间的目录名
CURRENT_TIME=$(date +"%m%d_%H%M")
OUTPUT_PATH="${BASE_PATH}/bag_r_${CURRENT_TIME}"

# 录制指定的话题
ros2 bag record -o "${OUTPUT_PATH}" /mavros/odometry/out /mavros/odometry/in &