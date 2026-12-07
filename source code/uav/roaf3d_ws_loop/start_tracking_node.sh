#!/bin/bash

mkdir -p log_tracking  # 创建 log_tracking 文件夹（如果不存在）


#./start_camera_forward.sh &
./start_yolo.sh &
source ./install/setup.bash
ros2 run pwm_control pwm_node &
ros2 launch aruco_tracking aruco_tracking_server.launch.py | tee "log_tracking/output_$(date +'%Y%m%d_%H%M%S').log" &
ros2 launch aruco_pose aruco_pose_cam.launch.py &       #开下摄像头＋识别
#./start_siyi_camera_forward.sh &
