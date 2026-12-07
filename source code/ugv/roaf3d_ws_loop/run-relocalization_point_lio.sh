workspace_name="roaf3d_ws_loop"

basepath=$(cd `dirname $0`; pwd)
cd $basepath

source ./install/setup.bash
#./fast_start_docker.sh &
./start_siyi_camera_forward.sh &
sleep 0.5
ros2 launch ugv_nav2 ackermann_nav2.launch.py &
sleep 0.5
ros2 launch livox_ros_driver2 mid360_up.launch.py &
sleep 1.0
#ros2 launch point_lio mapping_mid360indoor.launch.py &
ros2 launch point_lio mapping_server.launch.py &
sleep 0.1
sudo ip link set can0 up type can bitrate 500000
sleep 0.1
ros2 run hunter_base hunter_base_node &
#ros2 launch ranger_bringup ranger_mini_v2.launch.xml &
#ros2 launch yhs_can_control yhs_can_control.launch.py &
sleep 0.1
ros2 run can_transform can_receiver & 
#./start_siyi_camera_forward.sh &
sleep 0.5
#ros2 run can_receiver can_receiver_node &
sleep 0.1
mkdir -p log_tracking
bash -c "ros2 launch ugv_tracking ugv_tracking_server.launch.py | tee \"log_tracking/\$(date +'%m-%d-%H:%M:%S')_tracking.log\"" &\
sleep 0.1
# docker run -d --rm --network host --name fast_bridge ros:rolling-ros1-bridge \
#     ros2 run ros1_bridge dynamic_bridge \
#     --topic /out/cld/world_ugv@sensor_msgs/msg/PointCloud2 \
#     --topic /out_ugv@nav_msgs/msg/Odometry \
#     --topic /waypoint_generator/waypoints@nav_msgs/msg/Path \
#     --topic /cmd_vel@geometry_msgs/msg/Twist \
#     --topic /sdf_map/occupancy_inflate@sensor_msgs/msg/PointCloud2 \
#     --topic /hybrid_A_star@nav_msgs/msg/Path \ &
#docker run -d --rm --network host --name fast_bridge ros:rolling-ros1-bridge ros2 run ros1_bridge dynamic_bridge --bridge-all-topics &
mkdir -p /home/khadas/roaf3d_ws_loop/bag
#ros2 bag record -o /home/khadas/roaf3d_ws_loop/bag/bag_$(date +%Y%m%d_%H%M%S) /livox/lidar_192_168_144_147 /livox/imu_192_168_144_147 &
