#!/bin/bash

# 1. 设置路径
ONNX_PATH="input/yolo11n.onnx"
ENGINE_PATH="input/yolo11n.engine"

# 2. TensorRT 工具路径
TRT_EXEC=$(which trtexec)
if [ -z "$TRT_EXEC" ]; then
    # 如果找不到 trtexec，尝试 Jetson 默认路径
    TRT_EXEC="/usr/src/tensorrt/bin/trtexec"
fi

# 3. 检查 trtexec 是否存在
if [ ! -f "$TRT_EXEC" ]; then
    echo "[ERROR] 找不到 trtexec，请确认 TensorRT 是否安装。"
    exit 1
fi

# 4. 开始构建
echo "[INFO] 正在使用 TensorRT 构建引擎..."
$TRT_EXEC --onnx="$ONNX_PATH" \
          --saveEngine="$ENGINE_PATH" \
          --fp16 \
          --memPoolSize=workspace:4096 \
          --verbose

# 5. 检查结果
if [ $? -eq 0 ]; then
    echo "[SUCCESS] 引擎构建完成：$ENGINE_PATH"
else
    echo "[FAILED] 引擎构建失败"
fi
