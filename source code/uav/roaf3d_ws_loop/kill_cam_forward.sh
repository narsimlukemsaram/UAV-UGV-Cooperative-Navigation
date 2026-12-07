#!/bin/bash

# 查找 usb_cam_node 进程的 PID
PID=$(ps aux | grep '[u]sb_cam_forward' | awk '{print $2}')

# 检查是否找到了 PID
if [ -z "$PID" ]; then
    echo "usb_cam_sb_cam_forwardnode is not running."
else
    echo "Found usb_cam_forward with PID: $PID. Killing it..."
    kill $PID
    # 如果普通 kill 不行，可以使用 -9 强制终止进程
    # kill -9 $PID
    echo "usb_cam_forward process killed."
fi
