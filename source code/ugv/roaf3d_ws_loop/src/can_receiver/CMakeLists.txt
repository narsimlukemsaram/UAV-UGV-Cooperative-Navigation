cmake_minimum_required(VERSION 3.8)
project(can_receiver)

# 默认使用C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# 添加可执行文件
add_executable(can_receiver_node src/can_receiver_node.cpp)
# 添加目标依赖
ament_target_dependencies(can_receiver_node rclcpp std_msgs)

# 安装可执行文件
install(TARGETS can_receiver_node
  DESTINATION lib/${PROJECT_NAME})

# 导出依赖
ament_export_dependencies(rclcpp std_msgs)

# 安装包含目录（如果有头文件）
install(DIRECTORY include/
  DESTINATION include)

ament_package()
