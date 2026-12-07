#!/bin/bash

# 查找 usb_cam_node 进程的 PID
PID=$(ps aux | grep '[s]ave_image_service' | awk '{print $2}')

# 检查是否找到了 PID
if [ -z "$PID" ]; then
    echo "save_image_service is not running."
else
    echo "Found save_image_service with PID: $PID. Killing it..."
    # kill -SIGINT $PID
    kill -SIGTERM $PID
    # 如果普通 kill 不行，可以使用 -9 强制终止进程
    # kill -9 $PID
    echo "save_image_service process killed."
fi


PID=$(ps aux | grep '[a]8min_turn' | awk '{print $2}')

# 检查是否找到了PID
if [ -z "$PID" ]; then
    echo "a8min_turn is not running."
else
    echo "Found a8min_turn with PID: $PID.Killing it..."
    
    # 首先尝试优雅终止
    kill -SIGINT $PID 2>/dev/null
    
    # 等待3秒让进程正常退出
    sleep 3

    # 检查进程是否仍然存在
    if ps -p $PID > /dev/null; then
        echo "优雅终止失败，尝试强制终止..."
        kill -9 $PID 2>/dev/null
    fi
    
    echo "a8min_turn process killed."
fi


nodes=("/camera_executor" "/gimbal_service" "/mission_adapter")

for node in "${nodes[@]}"; do
    echo "Killing $node..."
    ros2 node kill $node 2>/dev/null || echo "Node $node not found"
done

# 可选：再使用 pkill 确保杀掉进程（按节点名可能不够精确，但可以按可执行文件名字）
pkill -f "camera_executor" 2>/dev/null
pkill -f "gimbal_service_node" 2>/dev/null
pkill -f "mission_adapter" 2>/dev/null