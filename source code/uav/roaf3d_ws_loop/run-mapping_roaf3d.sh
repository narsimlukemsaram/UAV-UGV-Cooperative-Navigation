#!/bin/bash
workspace_name="roaf3d_ws_loop"

# basepath=$(cd `dirname $0`; pwd)
# cd $basepath


cd /home/khadas/roaf3d_ws_loop

source ./install/setup.bash
source ~/.bashrc
source /opt/ros/humble/setup.bash

echo "[INFO] started at $(date)" > info.log

# 指定保存包的基础路径
BASE_PATH="/home/khadas/roaf3d_ws_loop/bag"

# 生成一个包含日期和时间的目录名
CURRENT_TIME=$(date +"%Y_%m_%d_%H_%M_%S")
OUTPUT_PATH="${BASE_PATH}/bag_p_${CURRENT_TIME}"

# 录制指定的话题
ros2 bag record -o "${OUTPUT_PATH}" /mavros/state /livox/imu_192_168_144_148 /livox/lidar_192_168_144_148 /mavros/odometry/out /mavros/odometry/in /aruco_pose /mavros/rc/in /camera/image &


# 创建文件夹    
mkdir -p log_mavros 
mkdir -p log_monitor 

./ego_start_docker.sh &
sleep 1
ros2 launch laser_copilot_bringup livox_driver.launch.py twd:=up 2>&1 | tee livox.log &
sleep 1

#ros2 launch point_lio mapping_server.launch.py 2>&1 | tee mapping.log &
ros2 launch roaf3d run.launch.py cfg_file:=mid360/outdoor.yaml &

sudo PYTHONUNBUFFERED=1 python3 /home/khadas/roaf3d_ws_loop/monitor_ttyTHS1.py > "log_monitor/monitor_$(date +'%Y%m%d_%H%M%S').log" 2>&1 &
sleep 1 
ros2 launch aruco_tracking px4_bringup.launch.py | tee "log_mavros/mavros_$(date +'%Y%m%d_%H%M%S').log" &



sleep 1
./bridge_part_topics.sh &
sleep 1
./start_tracking_node.sh &      #启动循迹节点
