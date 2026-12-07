#!/bin/bash
workspace_name="roaf3d_ws_loop"

basepath=$(cd `dirname $0`; pwd)
cd $basepath

source ./install/setup.bash

cd $basepath

ros2 launch aruco_tracking px4_bringup.launch.py &
# 启动mavros节点，进行RC消息转送
sleep 0.1

echo "Running a8min_turn node..."
ros2 run a8min_turn a8min_turn