安装并编译octomap_mapping

sudo apt update

sudo apt install ros-humble-octomap ros-humble-octomap-ros ros-humble-octomap-msgs

git clone https://github.com/OctoMap/octomap_mapping.git

colcon build --symlink-install

启动建图

ros2 launch ugv_nav2 octomap_mapping.launch.py

保存建图

ros2 run nav2_map_server map_saver_cli -f /home/rob/ugv_nav2_ws/src/ugv_nav2/maps/my_map -t /projected_map

启动nav2导航

无先验地图或建图时使用

ros2 launch ugv_nav2 ackermann_nav2.launch.py

使用先验地图

ros2 launch ugv_nav2 ackermann_nav2.launch.py use_localization:=True map:=/home/rob/ugv_nav2_ws/src/ugv_nav2/maps/my_map.yaml

ackermann_nav2.launch.py可设置参数

use_sim_time

use_rviz

use_localization

map
