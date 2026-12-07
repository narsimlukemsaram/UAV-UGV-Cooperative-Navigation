#!/bin/bash

# ���Ҳ�ɱ�� aruco_tracking ����
PID=$(pgrep -f "ros2 launch aruco_tracking")
if [ -n "$PID" ]; then
    echo "Killing process $PID..."
    kill $PID
    # �����ͨ kill ���У�ǿ��ɱ������
    # kill -9 $PID
    echo "Process killed."
else
    echo "No aruco_tracking process found."
fi

# 查找 usb_cam_node 进程的 PID
PID=$(ps aux | grep '[a]ruco_tarcking' | awk '{print $2}')

# 检查是否找到了 PID
if [ -z "$PID" ]; then
    echo "aruco_tarcking is not running."
else
    echo "Found aruco_tarcking with PID: $PID. Killing it..."
    kill $PID
    # 如果普通 kill 不行，可以使用 -9 强制终止进程
    # kill -9 $PID
    echo "aruco_tarcking process killed."
fi
