#!/bin/bash

mkdir -p log_siyi

source ./install/setup.bash
source ~/roaf3d_ws_loop/install/setup.bash
source /opt/ros/humble/setup.bash
source ~/server_0101/install/setup.bash
source /home/khadas/roaf3d_ws_loop/install/setup.bash



#ros2 run pwm_control pwm_node &

#ros2 launch mavros px4.launch  &

sleep 1

ros2 launch camera_driver camera_system.launch.py selected_devices:="zt6_front" 2>&1 | tee "log_siyi/output_$(date +'%Y%m%d_%H%M%S').log" &
# ros2 run save_image_service save_image_server 2>&1 | tee "log_siyi/output_$(date +'%Y%m%d_%H%M%S').log" &
 sleep 2
ros2 run gstreamer_manager manager &



# sleep 2
# ros2 run a8min_turn a8min_turn &

#ros2 run save_image_service save_test &
