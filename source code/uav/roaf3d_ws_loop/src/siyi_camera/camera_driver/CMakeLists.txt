cmake_minimum_required(VERSION 3.5)
project(camera_driver)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(camera_interfaces REQUIRED)
find_package(pluginlib REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(CURL REQUIRED)
find_package(nlohmann_json REQUIRED)

# 底层通信库
add_library(camera_command SHARED
  src/camera_command.cpp
)
target_include_directories(camera_command PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(camera_command rclcpp)



# UDP 驱动插件
add_library(gimbal_udp_driver SHARED
  src/gimbal_udp_driver.cpp
  src/siyi_media_client.cpp
)
target_link_libraries(gimbal_udp_driver 
  CURL::libcurl
  nlohmann_json::nlohmann_json
  camera_command
)
ament_target_dependencies(gimbal_udp_driver rclcpp camera_interfaces pluginlib)



# 服务节点
add_executable(gimbal_service_node src/gimbal_service_node.cpp)
ament_target_dependencies(gimbal_service_node rclcpp camera_interfaces pluginlib)
target_link_libraries(gimbal_service_node camera_command yaml-cpp)

install(TARGETS camera_command
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS gimbal_udp_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS gimbal_service_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

# 安装 config 目录
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  PATTERN ".svn" EXCLUDE
  PATTERN ".git" EXCLUDE
)

# 安装 launch 文件
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  PATTERN ".svn" EXCLUDE
  PATTERN ".git" EXCLUDE
)

# 导出插件描述文件
pluginlib_export_plugin_description_file(camera_driver camera_driver_plugins.xml)

ament_package()