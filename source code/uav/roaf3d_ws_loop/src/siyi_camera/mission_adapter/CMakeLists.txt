cmake_minimum_required(VERSION 3.5)
project(mission_adapter)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(camera_interfaces REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(camera REQUIRED)

add_executable(mission_adapter src/mission_adapter.cpp)
ament_target_dependencies(mission_adapter
  rclcpp
  camera_interfaces
  mavros_msgs
  std_msgs
)

install(TARGETS mission_adapter
  DESTINATION lib/${PROJECT_NAME}
)

# add_executable(array_to_gimbal_command src/array_to_gimbal_command.cpp)
# ament_target_dependencies(array_to_gimbal_command
#   rclcpp
#   std_msgs
#   camera_interfaces
# )

# install(TARGETS array_to_gimbal_command
#   DESTINATION lib/${PROJECT_NAME}
# )

add_executable(save_image_compat_adapter
  src/save_image_compat_adapter.cpp
)

ament_target_dependencies(save_image_compat_adapter
  rclcpp
  camera
  camera_interfaces
)

install(TARGETS
  save_image_compat_adapter
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()


