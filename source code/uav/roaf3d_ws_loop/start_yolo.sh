#!/bin/bash
source ./install/setup.bash 


DEVICE="/dev/video0"

# 手动
# v4l2-ctl -d $DEVICE --set-ctrl=auto_exposure=1
# v4l2-ctl -d $DEVICE --set-ctrl=exposure_time_absolute=2
# v4l2-ctl -d $DEVICE --set-ctrl=gain=200
# v4l2-ctl -d $DEVICE --set-ctrl=gamma=100
# v4l2-ctl -d $DEVICE --set-ctrl=saturation=20

# 自动
v4l2-ctl -d $DEVICE --set-ctrl=auto_exposure=3
v4l2-ctl -d $DEVICE --set-ctrl=gain=100
v4l2-ctl -d $DEVICE --set-ctrl=gamma=50
v4l2-ctl -d $DEVICE --set-ctrl=saturation=100



ros2 run camera usb_cam_forward \
  --ros-args -p CONFIG:="v4l2src device=$DEVICE ! image/jpeg,width=2592,height=1944,framerate=20/1 ! tee name=t \
    t. ! queue ! nvv4l2decoder mjpeg=1 ! nvvidconv flip-method=2 ! video/x-raw,format=BGRx,width=1920,height=1080 ! appsink emit-signals=true drop=true max-buffers=1 \
    t. ! queue ! nvv4l2decoder mjpeg=1 ! nvvidconv flip-method=2 ! video/x-raw(memory:NVMM),format=NV12,width=640,height=480 ! nvv4l2h264enc idrinterval=20 bitrate=800000 insert-sps-pps=true ! h264parse ! rtph264pay ! queue max-size-buffers=1 leaky=doownstream ! udpsink host=127.0.0.1 port=5001 sync=false async=false" \
    -p show_video:="false" -p fps:=30.0 &
    #能用，前视


cd /home/khadas/yolo_detect/build
./detect &