#!/bin/bash
source ./install/setup.bash 

ros2 run pwm_control pwm_node &

./stream.sh & 

ros2 run save_image_service save_image_server &