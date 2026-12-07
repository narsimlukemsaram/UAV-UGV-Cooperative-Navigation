cmake_minimum_required(VERSION 3.5)
project(camera_executor)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(camera_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(camera_executor src/camera_executor.cpp)
target_link_libraries(camera_executor yaml-cpp)
ament_target_dependencies(camera_executor
  rclcpp
  camera_interfaces
)

install(TARGETS camera_executor
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()