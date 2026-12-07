#!/bin/bash

mkdir -p log_siyi

source ./install/setup.bash
source ~/roaf3d_ws_loop/install/setup.bash
source /opt/ros/humble/setup.bash
source ~/server_0101/install/setup.bash
source /home/khadas/roaf3d_ws_loop/install/setup.bash


ros2 run save_image_service save_test &