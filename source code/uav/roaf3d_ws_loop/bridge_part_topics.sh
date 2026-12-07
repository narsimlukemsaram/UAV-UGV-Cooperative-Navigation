#!/bin/bash

# 启动容器（如果已运行，则不会影响）
docker start nervous_pascal &>/dev/null

# 在已有容器中执行 ros1_bridge（通过 EOF 传递多条命令）
docker exec -i nervous_pascal bash <<EOF
source /opt/ros/noetic/setup.bash
rosparam load bridge.yaml
source /opt/ros/rolling/setup.bash
ros2 run ros1_bridge parameter_bridge &
EOF

sleep 2  # 等待 ROS 桥接启动

# 启动 Python 脚本（创建独立进程组）
setsid python3 ego_to_mavros.py &  
PYTHON_PID=$!

# 清理函数
cleanup() {
    echo "执行精准清理..."

    # 终止 Python 进程树
    pkill -P $PYTHON_PID 2>/dev/null    
    kill -9 $PYTHON_PID 2>/dev/null     

    # 终止容器内的 ros2 run 进程
    docker exec -i nervous_pascal pkill -f "ros2 run" 2>/dev/null  

    # 停止 Docker 容器
    docker stop nervous_pascal

    exit 0
}

# 捕获 Ctrl+C（SIGINT）和其他退出信号
trap cleanup SIGINT SIGTERM EXIT

# 等待 Python 进程
wait $PYTHON_PID
