#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
YAML_FILE="$PACKAGE_DIR/config/precheck_params.yaml"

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

load_config() {
    [ -r "$YAML_FILE" ] || {
        echo "错误：配置文件不可读 $YAML_FILE" >&2
        exit 1
    }

    rtsp_source=$(parse_yaml "$YAML_FILE" "rtsp_source")
    ground_station_ip=$(parse_yaml "$YAML_FILE" "ground_station_ip")
    udp_port=$(parse_yaml "$YAML_FILE" "udp_port")
    bitrate=$(parse_yaml "$YAML_FILE" "bitrate")
    keyframe_period=$(parse_yaml "$YAML_FILE" "keyframe_period")
    check_vaapi=$(parse_yaml "$YAML_FILE" "check_vaapi")
    vaapi_device=$(parse_yaml "$YAML_FILE" "vaapi_device")
    check_rtsp_timeout=$(parse_yaml "$YAML_FILE" "check_rtsp_timeout")

    : ${check_vaapi:=true}
    : ${vaapi_device:=/dev/dri/renderD128}
    : ${check_rtsp_timeout:=5}

    [ -n "$rtsp_source" ] || {
        echo "错误：rtsp_source 不能为空" >&2
        exit 1
    }

    [ -n "$ground_station_ip" ] || {
        echo "错误：ground_station_ip 不能为空" >&2
        exit 1
    }

    [ -n "$udp_port" ] || {
        echo "错误：udp_port 不能为空" >&2
        exit 1
    }
}

check_vaapi() {
    [ "$check_vaapi" = "true" ] || return 0

    [ -e "$vaapi_device" ] || {
        echo "ERROR: VAAPI device not found: $vaapi_device" >&2
        return 1
    }

    gst-inspect-1.0 vaapih264dec >/dev/null 2>&1 || {
        echo "ERROR: vaapih264dec not available" >&2
        return 1
    }

    gst-inspect-1.0 vaapih264enc >/dev/null 2>&1 || {
        echo "ERROR: vaapih264enc not available" >&2
        return 1
    }
}

check_rtsp() {
    timeout "$check_rtsp_timeout" ffprobe -v error \
        -select_streams v \
        -show_entries stream=codec_name \
        "$rtsp_source" >/dev/null 2>&1
}

main() {
    load_config

    if check_vaapi && check_rtsp; then
        echo "GStreamer 预检通过" >&2
        cat <<EOF
export RTSP_SOURCE=$rtsp_source
export GROUND_STATION_IP=$ground_station_ip
export UDP_PORT=$udp_port
export BITRATE=$bitrate
export KEYFRAME_PERIOD=$keyframe_period
export VAAPI_DEVICE=$vaapi_device
EOF
    else
        echo "GStreamer 预检失败" >&2
        exit 1
    fi
}

main