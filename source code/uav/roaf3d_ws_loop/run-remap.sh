workspace_name="roaf3d_ws_loop"

basepath=$(cd `dirname $0`; pwd)
cd $basepath

source ./install/setup.bash
#./kill.sh

cd $basepath
sleep 1

ros2 launch loop_closure_node run.launch.py &

#sudo rm -fr /home/khadas/.ros/log/*

