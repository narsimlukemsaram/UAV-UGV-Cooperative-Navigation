#!/bin/bash

# 查找 usb_cam_node 进程的 PID
PID=$(ps aux | grep '[s]ave_image_service' | awk '{print $2}')

# 检查是否找到了 PID
if [ -z "$PID" ]; then
    echo "save_image_service is not running."
else
    echo "Found save_image_service with PID: $PID. Killing it..."
    kill -SIGINT $PID
    # 如果普通 kill 不行，可以使用 -9 强制终止进程
    # kill -9 $PID
    echo "save_image_service process killed."
fi


