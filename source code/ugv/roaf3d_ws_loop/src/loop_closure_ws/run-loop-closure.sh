#!/bin/bash

cd /home/khadas/vim4_new/loop_closure_ws
source install/setup.bash

ros2 launch loop_closure_node run.launch.py &
