cmake_minimum_required(VERSION 3.8)
project(gstreamer_manager)

# 编译器选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# ================ 节点编译 ===================
add_executable(manager src/manager.cpp)

ament_target_dependencies(manager
  rclcpp
)

target_link_libraries(manager
  yaml-cpp
)

install(TARGETS
manager
  DESTINATION lib/${PROJECT_NAME}
)

# ================ 安装配置文件 ==================
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# ================ 测试（可选） ==================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
