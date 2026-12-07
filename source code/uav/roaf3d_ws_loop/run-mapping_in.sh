workspace_name="roaf3d_ws_loop"

basepath=$(cd `dirname $0`; pwd)
cd $basepath

source ./install/setup.bash
#./kill.sh

cd $basepath
sleep 1
ros2 launch laser_copilot_bringup livox_driver.launch.py twd:=up &
sleep 1
ros2 launch roaf3d run.launch.py cfg_file:=mid360/indoor.yaml &
sleep 1
ros2 launch mavros px4.launch  &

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

cd /home/khadas/roaf3d_ws
ping -i 1 192.168.1.5 > ping_result &

#sudo rm -fr /home/khadas/.ros/log/*

