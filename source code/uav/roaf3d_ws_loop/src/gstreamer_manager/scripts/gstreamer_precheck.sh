#!/bin/bash

# 获取ROS包路径
PACKAGE_DIR="/home/khadas/roaf3d_ws_loop/src/siyi_camera/gstreamer_manager"
YAML_FILE="$PACKAGE_DIR/config/precheck_params.yaml"

# Python解析器
parse_yaml() {
    python3 -c "
import yaml, sys
try:
    with open('$1', 'r') as f:
        data = yaml.safe_load(f) or {}
        print(str(data.get('$2', '')).strip())
except Exception as e:
    print(f'YAML_ERROR:{e}', file=sys.stderr)
    sys.exit(1)
"
}

# 安全加载配置
load_config() {
    # 验证文件存在且可读
    [ -r "$YAML_FILE" ] || {
        echo "错误：配置文件不可读 $YAML_FILE" >&2
        exit 1
    }

    # 加载所有参数（保持与YAML相同的命名风格）
    rtsp_source=$(parse_yaml "$YAML_FILE" "rtsp_source")
    ground_station_ip=$(parse_yaml "$YAML_FILE" "ground_station_ip")
    udp_port=$(parse_yaml "$YAML_FILE" "udp_port")
    bitrate=$(parse_yaml "$YAML_FILE" "bitrate")
    check_nvidia=$(parse_yaml "$YAML_FILE" "check_nvidia")
    check_rtsp_timeout=$(parse_yaml "$YAML_FILE" "check_rtsp_timeout")

    # 验证关键参数
    if [ -z "$rtsp_source" ]; then
        echo "错误：rtsp_source不能为空" >&2
        exit 1
    fi

    # 设置默认值
    : ${check_nvidia:=true}
    : ${check_rtsp_timeout:=5}
}

# 硬件检查函数
check_nvidia() {
    [ "$check_nvidia" = "true" ] || return 0
    if ! gst-inspect-1.0 nvv4l2decoder >/dev/null 2>&1; then
        echo "ERROR: NVIDIA decoder not available" >&2
        return 1
    fi
}

# RTSP连通性检查
check_rtsp() {
    timeout "$check_rtsp_timeout" ffprobe -v error \
        -select_streams v \
        -show_entries stream=codec_name \
        "$rtsp_source" >/dev/null 2>&1
}

# 主执行流程
# 主执行流程
main() {
    # 加载配置
    load_config || exit 1

    # 执行检查
    if check_nvidia && check_rtsp; then
        echo "GStreamer 预检通过" >&2
        cat <<EOF
export RTSP_SOURCE=$rtsp_source
export GROUND_STATION_IP=$ground_station_ip
export UDP_PORT=$udp_port
export BITRATE=$bitrate
EOF
    else
        echo "GStreamer 预检失败" >&2
        exit 1
    fi
}


# 执行主函数
main