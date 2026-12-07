# ROS2 3Dviewer server
## server是什么？
**作为3Dviewer软件的服务端，根据软件端的操作在设备端运行相应的算法，包括扫描（里程计、建图）、闭环处理、基于先验地图的重定位**  
## 编译时可能遇到的问题
- **安装pcl-ros**  
sudo apt install ros-humble-pcl-ros
- **找不到140.211.166.134 90**  
sudo apt-get update
- **安装glog**  
sudo apt-get install libgoogle-glog-dev
- **安装GTSAM**  
cd gtsam4.2  
mkdir build && cd build  
cmake ..  
make -j8  
sudo make install  
## 首次使用需要修改的内容：
1. 修改sever.cpp中 basePath_、bagSavePath_
## 使用方法
1. 编译  
colcon build --symlink-install
2. 刷新环境变量  
source install/setup.bash
3. 启动server,默认使用roaf3d作为SLAM算法  
ros2 run server  
如果想使用point-lio,执行：  
ros2 run server point_lio

