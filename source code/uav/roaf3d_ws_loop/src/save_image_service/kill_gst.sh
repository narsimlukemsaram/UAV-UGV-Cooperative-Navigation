#!/bin/bash

# 获取 gst-launch-1.0 的所有 PID
pids=$(pgrep gst-launch-1.0)

# 检查是否有进程
if [ -n "$pids" ]; then
    echo "Sending SIGINT (Ctrl+C) to gst-launch-1.0 processes: $pids"
    kill -2 $pids  # 或者使用 kill -SIGINT $pids
else
    echo "No gst-launch-1.0 process found."
fi
