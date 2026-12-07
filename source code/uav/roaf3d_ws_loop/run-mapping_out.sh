workspace_name="roaf3d_ws_loop"

basepath=$(cd `dirname $0`; pwd)
cd $basepath

source ./install/setup.bash
#./kill.sh

cd $basepath
sleep 1
ros2 launch laser_copilot_bringup livox_driver.launch.py twd:=down &
sleep 1
ros2 launch roaf3d run.launch.py cfg_file:=mid360/outdoor.yaml &
sleep 1
ros2 launch mavros px4.launch fcu_url:=udp://:14550@192.168.1.5:21467 &

#sudo chmod -R 777 /dev/ttyACM0
#ros2 launch mavros px4.launch fcu_url:=serial:///dev/ttyACM0:115200 &

sleep 1
ros2 launch laser_copilot_bringup offboard_mode.launch.py use_controller:=True &

#sleep 1
#ros2 launch laser_copilot_bringup offboard_mode.launch.py &
#sleep 1
#ros2 launch laser_copilot_applications traj_replayer.launch.py file_path:=/home/khadas/roaf3d_ws/prior_map/ros2bag 20xx &
#modify outdoor/indoor.yaml

sleep 1
cd /mnt/mydisk
ros2 bag record /livox/lidar /livox/imu &
sleep 1
#cd /home/khadas/roaf3d_ws/prior_map
#cd /mnt/mydisk/prior_map

#ros2 bag record /mavros/odometry/out /out/cld/world /mavros/odometry/in &

cd /home/khadas/roaf3d_ws_loop
ping -i 1 192.168.1.5 > ping_result &

#sudo rm -fr /home/khadas/.ros/log/*

