export RTSP_SOURCE="rtsp://192.168.145.30:8554/main.264"
export GROUND_STATION_IP="192.168.144.100"
export UDP_PORT=5000
export MAX_BITRATE=12000000  # 峰值码率

MAX_RETRIES=20
RETRY_DELAY=3

# 静默预检函数
hardware_precheck() {
    echo "正在执行硬件预检..."
    
    # 1. 检查NVIDIA编解码器可用性
    if ! gst-inspect-1.0 nvv4l2decoder > /dev/null 2>&1; then
        echo "错误：未检测到nvv4l2decoder插件"
        return 1
    fi

    # 2. 快速RTSP连通性测试（缩短超时时间）
    if ! timeout 5 ffprobe -v error -select_streams v -show_entries stream=codec_name \
         -of default=noprint_wrappers=1:nokey=1 "$RTSP_SOURCE" > /dev/null 2>&1; then
        echo "错误：无法访问RTSP源"
        return 1
    fi

    # 3. 测试UDP端口可用性
    if ! nc -zvu $GROUND_STATION_IP $UDP_PORT > /dev/null 2>&1; then
        echo "警告：无法验证UDP端口连通性（可能被防火墙阻挡）"
    fi

    # 4. 内存带宽预分配测试（可选）
    if ! dd if=/dev/zero of=/dev/null bs=1M count=100 > /dev/null 2>&1; then
        echo "警告：内存带宽测试异常"
    fi

    echo "硬件预检通过"
    return 0
}

# 等待RTSP流就绪
echo "等待RTSP流初始化..."
until ffprobe -v error -select_streams v -show_entries stream=codec_name \
      -of default=noprint_wrappers=1:nokey=1 "$RTSP_SOURCE" > /dev/null 2>&1; do
    sleep 1
done

# 第一阶段：静默预检
if ! hardware_precheck; then
    echo "硬件预检失败，将在3秒后尝试强制启动..."
    sleep 3
fi

for ((i=1; i<=MAX_RETRIES; i++)); do
    echo "尝试启动 GStreamer（第 $i 次）..."
    
    gst-launch-1.0 -e \
    rtspsrc location=$RTSP_SOURCE \
      latency=0 \
      protocols=udp \
      retry=5 \
      timeout=1 \
    ! queue max-size-buffers=2 leaky=upstream max-size-time=0 max-size-bytes=0 \
    ! rtph264depay \
    ! h264parse \
    ! nvv4l2decoder \
      output-io-mode=0 \
      disable-dpb=true \
      enable-error-check=0 \
    ! "video/x-raw(memory:NVMM),format=NV12" \
    ! nvv4l2h264enc \
      maxperf-enable=1 \
      bitrate=2000000 \
      control-rate=0 \
      ratecontrol-enable=1 \
      preset-level=1 \
      num-B-Frames=0 \
      insert-sps-pps=1 \
      disable-cabac=0 \
      profile=0 \
      num-Ref-Frames=0 \
    ! rtph264pay \
      config-interval=-1 \
      pt=96 \
    ! udpsink \
      host=$GROUND_STATION_IP \
      port=$UDP_PORT \
      qos-dscp=46 \
      sync=false \
      async=true \

# cleanup
# 检查 gst-launch 的退出码
    if [ $? -eq 0 ]; then
        echo "GStreamer 成功启动。"
        break
    else
        echo "GStreamer 启动失败，等待 $RETRY_DELAY 秒后重试..."
        sleep $RETRY_DELAY
    fi
done

if [ $i -gt $MAX_RETRIES ]; then
    echo "超过最大重试次数，GStreamer 启动失败。"
    exit 1
fi