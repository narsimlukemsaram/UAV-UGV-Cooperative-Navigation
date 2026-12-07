#!/bin/bash



NODE_NAME="gstreamer_manager"

# 查找该节点的进程（排除grep自身）
pid=$(ps -ef | grep "$NODE_NAME" | grep -v grep | awk '{print $2}')

if [ -z "$pid" ]; then
    echo "未找到节点 [$NODE_NAME] 的进程，可能未启动或已退出。"
    exit 1
fi

echo "准备杀死 [$NODE_NAME] 节点，PID: $pid"
sudo kill $pid

if [ $? -eq 0 ]; then
    echo "已成功终止节点 [$NODE_NAME]（PID: $pid）"
else
    echo "终止节点失败。"
fi

