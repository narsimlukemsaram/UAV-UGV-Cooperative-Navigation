#!/bin/bash
#ros2 run pwm_control pwm_node &
ros2 run camera usb_cam_forward \
  --ros-args -p CONFIG:="v4l2src device=/dev/video0 ! image/jpeg,width=1280,height=720,framerate=30/1 ! tee name=t \
    t. ! queue ! nvv4l2decoder mjpeg=1 ! nvvidconv flip-method=2 ! video/x-raw(memory:NVMM),format=NV12,width=1280,height=720 ! nvv4l2h264enc bitrate=5000000 preset-level=1 insert-sps-pps=true maxperf-enable=1 ! rtph264pay ! udpsink host=192.168.144.100 port=5000 sync=false async=false \
    t. ! queue ! nvv4l2decoder mjpeg=1 ! nvvidconv flip-method=2 ! video/x-raw,format=BGRx,width=1280,height=720 ! appsink emit-signals=true drop=true max-buffers=1 " \
    -p show_video:="false" -p fps:=30.0
    #能用

# 如果摄像头支持H264格式输出 使用下面的指令 注意参数的更改
# ros2 run camera usb_cam_forward  --ros-args -p IP:="v4l2src device=/dev/video2 ! video/x-h264, width=1280, height=720, framerate=30/1, bitrate=5000000 ! rtph264pay ! udpsink host=192.168.144.100 port=5000 sync=false async=false t. ! queue ! videoconvert ! appsink emit-signals=true drop=true max-buffers=1"
# 如果摄像头支持YUYV格式输出 使用下面的指令 
# ros2 run camera usb_cam_forward  --ros-args -p IP:="v4l2src device=/dev/video2 ! video/x-raw,format=YUY2,width=1280,height=720,framerate=10/1 ! nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! nvv4l2h264enc bitrate=5000000 preset-level=2 insert-sps-pps=true maxperf-enable=1 ! rtph264pay ! udpsink host=192.168.144.100 port=5000 sync=false async=false t. ! queue ! videoconvert ! appsink emit-signals=true drop=true max-buffers=1"
# v4l2src device=/dev/video2 ! "video/x-h264, width=1920, height=1080, framerate=30/1, bitrate=1000000" ! rtph264pay ! udpsink host=192.168.1.123 port=5000 sync=false async=false
# ros2 run camera usb_cam_forward  --ros-args -p device:="/dev/video2" -p width:=1920 -p height:=1080 -p framerate:=30 -p bitrate:=4000000 -p IP:="192.168.1.123" -p PORT:=5000 #-p enc:="nvv4l2h264enc"
# 可使用以下指令查看摄像头支持的输出格式
# v4l2-ctl --device=/dev/video2 --list-formats-ext
# ioctl: VIDIOC_ENUM_FMT
#         Type: Video Capture

#         [0]: 'MJPG' (Motion-JPEG, compressed)
#                 Size: Discrete 320x240
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 480x272
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 640x360
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 640x480
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 800x600
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1024x576
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps) 
#                 Size: Discrete 1280x720
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1440x1080
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1920x1080
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#         [1]: 'H264' (H.264, compressed)
#                 Size: Discrete 320x240
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 480x272
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 640x360
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 640x480
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 800x600
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1024x576
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1280x720
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1440x1080
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1920x1080
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 320x240
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 480x272
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 640x360
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 640x480
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 800x600
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                 Size: Discrete 1024x576
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.040s (25.000 fps)
#         [2]: 'YUYV' (YUYV 4:2:2)
#                 Size: Discrete 320x240
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 480x272
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 640x360
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 640x480
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 800x600
#                         Interval: Discrete 0.067s (15.000 fps)
#                 Size: Discrete 1024x576
#                         Interval: Discrete 0.100s (10.000 fps)
#                 Size: Discrete 1280x720
#                         Interval: Discrete 0.100s (10.000 fps)

# v4l2-ctl --device=/dev/video0 --list-formats-ext
# ioctl: VIDIOC_ENUM_FMT
#         Type: Video Capture

#         [0]: 'MJPG' (Motion-JPEG, compressed)
#                 Size: Discrete 1920x1080
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 1280x720
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 3840x2160
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 640x480
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 800x600
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 1024x768
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 1280x960
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 1600x1200
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 2048x1536
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 2592x1944
#                         Interval: Discrete 0.033s (30.000 fps)
#                 Size: Discrete 3840x2880
#                         Interval: Discrete 0.050s (20.000 fps)
#         [1]: 'YUYV' (YUYV 4:2:2)
#                 Size: Discrete 1920x1080
#                         Interval: Discrete 0.200s (5.000 fps)
#                 Size: Discrete 1280x720
#                         Interval: Discrete 0.100s (10.000 fps)
#                 Size: Discrete 3840x2160
#                         Interval: Discrete 0.667s (1.500 fps)
#                 Size: Discrete 640x480
#                         Interval: Discrete 0.033s (30.000 fps)
#                         Interval: Discrete 0.667s (1.500 fps)
#                 Size: Discrete 800x600
#                         Interval: Discrete 0.050s (20.000 fps)
#                 Size: Discrete 1024x768
#                         Interval: Discrete 0.067s (15.000 fps)
#                 Size: Discrete 1280x960
#                         Interval: Discrete 0.133s (7.500 fps)
#                 Size: Discrete 1600x1200
#                         Interval: Discrete 0.200s (5.000 fps)
#                 Size: Discrete 2048x1536
#                         Interval: Discrete 0.400s (2.500 fps)
#                 Size: Discrete 2592x1944
#                         Interval: Discrete 0.400s (2.500 fps)
#                 Size: Discrete 3840x2880
#                         Interval: Discrete 0.667s (1.500 fps)
