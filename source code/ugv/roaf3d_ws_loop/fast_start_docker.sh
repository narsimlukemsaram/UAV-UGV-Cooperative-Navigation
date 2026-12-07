#!/bin/bash

# source /opt/ros/humble/setup.bash
# ros2 node kill /drone_0_ego_planner_node

sudo docker start fast_planner

# 启动 Docker 容器并进入交互模式
sudo docker exec -i fast_planner bash <<EOF
  # 进入 ego_ws 目录
  cd /fast_planner
  # 源 ROS 环境
  source /opt/ros/noetic/setup.bash
  source devel/setup.bash

  # 启动 ROS launch 文件
  ./fast_planner.sh 2>&1 | tee "./fast_log/output$(date +'%Y%m%d_%H%M%S').log"
EOF

# 退出容器后脚本退出
echo "Script execution finished."


