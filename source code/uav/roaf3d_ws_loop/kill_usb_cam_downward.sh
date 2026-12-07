#!/bin/bash
pid=$(ps -aux | grep '[u]sb_cam_node' | grep -v grep | awk '{print $2}')
if [ ! -z "$pid" ]; then
  kill $pid
  echo "Node /usb_cam with PID $pid has been killed."
else
  echo "Node /usb_cam not found."
fi
pid=$(ps -aux | grep '/aruco_detector_mul' | grep -v grep | awk '{print $2}')
if [ ! -z "$pid" ]; then
  kill $pid
  echo "Node /aruco_detector_mul with PID $pid has been killed."
else
  echo "Node /aruco_detector_mul not found."
fi

