#!/bin/bash
# monitor_udp_light.sh

#!/bin/bash
# monitor_stream_fixed.sh

TARGET_IP="192.168.145.35"  # 这是enxf8e43b60fdf1接口的IP
UDP_PORT="37260"             # 保持您设定的UDP端口
INTERFACE="enxf8e43b60fdf1"  # 这是192.168.145.35所在的物理接口

echo "=== 开始监控 ==="
echo "时间戳,CPU(%),GPU(%),内存(MB),UDP接收包,UDP丢包"

# 检查gst-launch进程是否存在
GST_PID=$(pgrep gst-launch)
if [ -z "$GST_PID" ]; then
    echo "未找到gst-launch进程，请确认是否已启动流媒体服务"
    exit 1
fi

# 初始化计数器
get_udp_stats() {
    # 使用内核统计信息（低开销方案）
    cat /proc/net/udp | awk -v port=$(printf '%04X' $UDP_PORT) \
    '$2 ~ ":" port {rx+=$3; drops+=$13} END {print rx,drops}'
}

read INIT_RX INIT_DROPS <<< $(get_udp_stats)

while true; do
    # CPU使用率（添加错误处理）
    CPU=$(top -bn1 -p $GST_PID 2>/dev/null | tail -1 | awk '{print $9}')
    CPU=${CPU:-0}  # 如果获取失败则设为0
    
    # GPU使用率
    GPU=$(sudo tegrastats 2>/dev/null | grep -oP 'GPU \K[0-9]+' || echo 0)
    
    # 内存使用
    MEM=$(free -m | awk '/Mem:/ {print $3}')
    
    # 获取当前UDP统计
    read CURRENT_RX CURRENT_DROPS <<< $(get_udp_stats)
    
    # 计算差值
    RX_PKTS=$((CURRENT_RX - INIT_RX))
    DROPS=$((CURRENT_DROPS - INIT_DROPS))
    
    # 更新初始计数
    INIT_RX=$CURRENT_RX
    INIT_DROPS=$CURRENT_DROPS
    
    # 输出数据
    echo "$(date '+%H:%M:%S'),$CPU,$GPU,$MEM,$RX_PKTS,$DROPS"
    
    sleep 1
done