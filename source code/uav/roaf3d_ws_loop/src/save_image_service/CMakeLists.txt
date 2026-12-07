cmake_minimum_required(VERSION 3.8)
project(save_image_service)

# 设置编译器选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖项
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(CURL REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rosidl_default_generators REQUIRED)  # 接口生成核心依赖
find_package(camera REQUIRED)


# 添加 camera 源码子目录
# add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../camera)

# ================== 节点配置 ==================
# save_image_service节点
add_executable(save_image_server src/save_image_server.cpp)
ament_target_dependencies(save_image_server
  rclcpp
  std_srvs
  std_msgs
  rosidl_default_runtime  # 必须添加的运行时依赖
  camera
)
# 额外补充
target_link_libraries(save_image_server
  yaml-cpp
  CURL::libcurl
  nlohmann_json::nlohmann_json

)
install(TARGETS save_image_server DESTINATION lib/${PROJECT_NAME})

# save_test测试节点
add_executable(save_test src/save_test.cpp)
ament_target_dependencies(save_test
  rclcpp
  rosidl_default_runtime
  camera
)
target_link_libraries(save_test
  # ${PROJECT_NAME}_interfaces

)
install(TARGETS save_test DESTINATION lib/${PROJECT_NAME})

# # ============== 安装接口文件 ================
# install(
#   DIRECTORY 
#     include/
#     ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp/
#   DESTINATION 
#     include
# )

# install(
#   ARCHIVE DESTINATION lib
#   LIBRARY DESTINATION lib
#   RUNTIME DESTINATION bin
# )

# 启用测试
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
