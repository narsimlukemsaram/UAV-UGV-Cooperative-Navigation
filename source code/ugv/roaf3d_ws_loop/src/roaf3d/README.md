roaf3d的重定位版本
-------------------------------------
# 这是什么

ROS2 **foxy/humble** 版本的 [fast-lio](https://github.com/hku-mars/FAST_LIO)

后面可能会有更多的修改，逐渐脱 fast lio 的工作模式

# 如何编译

## 编译要求

1. [livox sdk2](https://github.com/Livox-SDK/Livox-SDK2)
2. [livox ros driver2（custom 分支）](https://github.com/HopeCollector/livox_ros_driver2.git)

执行下面的代码，不要直接下载代码

```sh
cd src
git clone -b custom https://github.com/HopeCollector/livox_ros_driver2.git
cd livox_ros_driver2
chmod +x ./build
./build humble
```

3. [ouster_ros](https://github.com/ouster-lidar/ouster-ros/tree/ros2)

## 编译

- 生成私有配置
``` bash
cd src/fast_lio
cp -r cfg cfg_private
cp -r launch launch_private
```

- 回到工作空间根目录，执行下面指令

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers <一个不要太大的数字，防止死机>
```

# 使用

1. 在 `cfg_private` 中修改配置文件，这样不会因为更新代码而丢失配置
2. 修改 `launch_private` 中的文件，原因同上，其中 `debug.py` 文件会启动 `gdbserver` 并监听 3000 端口，调试器可以连接其进行调试
3. 启动 launch 文件

```bash
ros2 launch fast_lio <launch_private文件夹中配置文件的名字> cfg_file:=<cfg_private文件夹中的配置文件名字如 mid360/indoor.yaml>
```

# todo_list

- [ ] 添加 velodyne 的支持。
- [x] 将 fast_lio_node 中关于滤波器的部分提取到 odom_processor 中
- [x] odom 的输入输出都使用定义好的类型，尽量不直接引入第三方库
- [x] 使用结构体传递参数，在 fast lio node 中统一赋值，而不是传递指针给各个模块
- [x] 修改 CMake 的组织方式
- [x] 修改全局资源的内容，能不用全局的尽量不用全局的
- [x] 精简 cmn 的内容
- [x] 解除 lidar_processor 对 rclcpp 的依赖（可以彻底删除这部分）
- [x] 解除 cmn 对 rclcpp 的依赖（可以彻底删除这部分）
