#!/bin/bash

for i in {1}; do
    echo "第 $i 次尝试发送 SIGINT..."

    # 找 gst-launch-1.0 的 PID
    gst_pids=$(pgrep gst-launch-1.0)

   

    if [ -n "$gst_pids" ]; then
        echo "  -> 发送 SIGINT 给 gst-launch-1.0: $gst_pids"
        sudo kill -SIGINT $gst_pids
        sudo kill $gst_pids
    else
        echo "  -> 未找到 gst-launch-1.0 进程"
    fi


    sleep 0.1s
done
