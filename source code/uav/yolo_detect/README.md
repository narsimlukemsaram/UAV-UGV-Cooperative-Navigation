# YOLO + TensorRT 目标检测程序

## 1. 项目结构

```
.
├── build/        # 编译生成文件与最终可执行程序
├── deploy/       # 外部依赖库（YOLO目标检测相关）
├── lib/          # 动态库（YOLO目标检测相关）
├── input/        # 运行所需输入文件
│   ├── yolo11n.engine
│   ├── yolo11n.onnx
│   └── labels.txt
└── main.cpp      # 主程序
```

各目录说明：

* **lib/**
  存放与 YOLO 目标检测相关的动态库。

* **deploy/**
  外部依赖库，与 YOLO 推理相关。

* **build/**
  编译过程中生成的文件以及最终的可执行程序。

* **input/**
  程序运行时需要的输入文件，包括：

  * YOLO 模型
  * TensorRT engine 文件
  * 标签文件

---

# 2. 编译方法

在项目根目录yolo_detect执行：

```bash
cmake .. -DTRT_PATH=/usr/lib/aarch64-linux-gnu
cmake --build . --config Release -j$(nproc)
```

编译完成后，可执行文件会生成在：

```
build/
```

---

# 3. 运行方法

进入 `build` 目录运行：

```bash
./detect
```
或者，直接运行包括图传在内的脚本：
首先需要将./start_yolo.sh脚本复制或者移动到roaf_3d_loop文件夹内，然后在roaf_3d_loop文件夹内运行：
```bash
./start_yolo.sh
```
---

# 4. TensorRT Engine 版本问题

如果运行时出现如下错误：

```
ERROR: IRuntime::deserializeCudaEngine: Error Code 1: Serialization 
(Serialization assertion safeVersionRead == kSAFE_SERIALIZATION_VERSION failed.
Version tag does not match. 
Note: Current Version: 0, Serialized Engine Version: 239)

Error: Failed to deserialize CUDA engine.
```

说明当前 **TensorRT 版本与 engine 文件版本不匹配**。

需要进入yolo_detect目录，重新生成 engine 文件：

```bash
./build_engine.sh
```

生成的 `yolo11n.engine` 文件需要放在：

```
input/
```

目录下。

---

# 5. 代码说明

## 上传速度控制

在 **main.cpp 第14行**

```cpp
UPLOAD_INTERVAL_MS
```

该变量表示 **最短上传间隔（毫秒）**。

修改该变量即可调整上传速度。

---

## 图像上传函数

图像上传相关代码位于：

```
main.cpp
第60行 ~ 第90行
```

可以在该函数中修改上传逻辑。

---

## 实时检测窗口

代码：

```
main.cpp 第154行
```

用于显示实时检测结果窗口。

如果不需要窗口显示，可以将该代码 **注释掉**。

---

# 6. 总结

本程序基于 **YOLO + TensorRT** 实现目标检测：

* TensorRT 用于推理加速
* YOLO 用于目标检测
* 通过 `detect` 程序执行推理
* 支持实时显示检测结果
* 支持图像上传功能

如遇 TensorRT 版本不匹配问题，需要重新生成 `.engine` 文件。
