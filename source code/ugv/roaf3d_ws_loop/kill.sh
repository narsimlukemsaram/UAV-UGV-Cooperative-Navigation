docker stop -t 1 fast_planner

docker stop -t 1 fast_bridge

killall -SIGINT component_container   #laser_copilot_bringup livox_driver.launch.py

killall -SIGINT roaf3d   #roaf3d

killall -SIGINT pointlio_mapping

killall -SIGINT component_container  #offboard_mode.launch.py

killall -SIGINT laser_copilot_applications #traj_replayer.launch.py ??????????

killall -SIGINT loop_closure_node #
kill -9 $(ps -ef | grep loop_closure_node | awk '{print $2}') #?????

pkill -f bag

killall -9 hunter_base_node
killall -9 ranger_base_node

killall -SIGINT livox_ros_drive

./kill_gst_mana.sh &
./kill_siyi.sh &
./kill_gst.sh &

killall -SIGINT ugv_tracking_node 

killall -9 can_receiver_node

killall -9 yhs_can_control_node 
killall -9 planner_server 
killall -9 controller_server 
killall -9 behavior_server 
killall -9 smoother_server 
killall -9 bt_navigator 
killall -9 waypoint_follower 
killall -9 velocity_smoother 
killall -9 static_transform_publisher
killall -9 lifecycle_manager 
killall -9 UgvNav2TransNode
killall -9 lifecycle_manager 
killall -9 ugv_nav2_trans_node 