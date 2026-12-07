export RTSP_SOURCE="rtsp://192.168.145.30:8554/main.264"
export GROUND_STATION_IP="192.168.144.100"
export UDP_PORT=5000
export MAX_BITRATE=12000000  # 峰值码率
export GST_DEBUG=rtspsrc:5,rtp:5

MAX_RETRIES=20
RETRY_DELAY=2

until ffprobe -v error -select_streams v -show_entries stream=codec_name -of default=noprint_wrappers=1:nokey=1 "rtsp://192.168.145.30:8554/main.264" &>/dev/null; do
  echo "等待 RTSP 流数据就绪..."
  sleep 1
done


for ((i=1; i<=MAX_RETRIES; i++)); do
    echo "尝试启动 GStreamer（第 $i 次）..."
    
    gst-launch-1.0 -e \
    rtspsrc location=$RTSP_SOURCE \
      latency=0 \
      protocols=tcp \
      retry=5 \
      timeout=1 \
      tcp-timeout=3000000 \ 
    ! queue max-size-buffers=2 leaky=upstream max-size-time=0 max-size-bytes=0 \
    ! rtph265depay \
    ! h265parse \
    ! nvv4l2decoder \
      output-io-mode=0 \
      disable-dpb=true \
      enable-error-check=0 \
    ! "video/x-raw(memory:NVMM),format=NV12" \
    ! nvv4l2h265enc \
      maxperf-enable=1 \
      rc-mode=3 \ 
      qp-range="24,24:24,24" \
      bitrate=0 \
      control-rate=0 \
      ratecontrol-enable=1 \
      preset-level=0 \
      num-B-Frames=0 \
      insert-sps-pps=1 \
      disable-cabac=0 \
      profile=0 \
      num-Ref-Frames=0 \
    ! rtph265pay \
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