#!/bin/bash

# source /opt/ros/humble/setup.bash
# ros2 node kill /drone_0_ego_planner_node

docker start ego_swarm

# 捕捉 Ctrl+C (SIGINT) 信号
#trap 'echo "Received SIGINT, stopping the container..."; docker exec -i infallible_morse pkill -f "roslaunch"; exit' SIGINT
trap 'echo "Received SIGINT, stopping the container and ros2 bag..."; pkill -f "ros2 bag"; docker exec -i ego_swarm pkill -f "roslaunch"; exit' SIGINT

source /opt/ros/humble/setup.bash
#ros2 bag record    /drone_0_ego_planner_node/grid_map/occupancy_inflate \
#                   /out/cld/body \
#                   /out/cld/world \
#                   /move_base_simple/goal \
#                   /path \
#                   /tf \
#                   /tf2 \
#                   /mavros/odometry/out \
#		              /ego_series_output -o /home/khadas/workspace/ego_ws/ego_bag/output$(date +'%Y%m%d_%H%M%S') &  # 将包文件保存在 /home/khadas/ros_bags# 目录下，并在后台运行

# 启动 Docker 容器并进入交互模式
docker exec -i ego_swarm bash <<EOF
  # 进入 ego_ws 目录
  cd /ego_ws
  # 源 ROS 环境
  source /opt/ros/noetic/setup.bash
  source devel/setup.bash

  # 启动 ROS launch 文件
  roslaunch ego_planner single_run_in_exp.launch 2>&1 | tee "./ego_log/output$(date +'%Y%m%d_%H%M%S').log"
EOF

# 退出容器后脚本退出
echo "Script execution finished."

