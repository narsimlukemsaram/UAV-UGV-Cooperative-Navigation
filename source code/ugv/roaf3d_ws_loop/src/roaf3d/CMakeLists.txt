cmake_minimum_required(VERSION 3.8)
project(roaf3d)

add_compile_options( -std=c++2a -O3)

option(OPT_PUB_FULL_TOPIC
  "publish full topic(cld path odom tf) if ON otherwise only odom will be published" ON)
option(OPT_PUB_DEBUG
  "publish debug topic if ON " OFF)
option(OPT_PX4_ROS2
  "publish px4_msgs::msg::VehicleOdometry instead of nav_msgs::msg::Odometry" OFF)

# find dependencies
find_package(PCL REQUIRED QUIET) # 让 pcap 的报警消失，这东西用不上
find_package(Eigen3 REQUIRED)
find_package (ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies ()

include_directories(${CMAKE_CURRENT_LIST_DIR})
add_subdirectory(3rdpart)
add_subdirectory(roaf3d)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  cfg_private/
  DESTINATION share/${PROJECT_NAME}/cfg
)

install(DIRECTORY
  launch_private/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_auto_package()
