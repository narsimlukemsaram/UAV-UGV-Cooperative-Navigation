#killall -9 fast_lio_node
#pkill fast_lio_node

#killall -9 livox_ros_driver2_node

#killall record

echo "========== CLEANUP STARTED at $(date) =========="
echo "========== CLEANUP STARTED at $(date) =========="
echo "========== CLEANUP STARTED at $(date) =========="
echo "========== CLEANUP STARTED at $(date) =========="


killall -9 component_container   #laser_copilot_bringup livox_driver.launch.py

killall -9 roaf3d   #roaf3d

killall -9 pointlio_mapping

killall -9 mavros_node   #mavros px4.launch

killall -9 component_container  #offboard_mode.launch.py

killall -9 laser_copilot_applications #traj_replayer.launch.py ??????????

killall -9 loop_closure_node #
kill -9 $(ps -ef | grep loop_closure_node | awk '{print $2}') #?????

pkill -f bag

pkill -f 192.168.1.5

./tracking_kill.sh &                    #关掉可能的循迹节点
./kill_cam_forward.sh &             #关掉可能存在的前置相机
./kill_usb_cam_downward.sh &            #关掉可能的下视相机
./kill_pwm_control.sh &                 #关掉pwm和io控制

./kill_gst_mana.sh &
./kill_siyi.sh &
./kill_gst.sh &

docker stop -t 1 ego_swarm
docker stop -t 1 nervous_pascal

killall -9 python3 
killall static_transform_publisher
killall detect






