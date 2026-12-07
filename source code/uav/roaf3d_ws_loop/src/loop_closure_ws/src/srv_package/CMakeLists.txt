cmake_minimum_required(VERSION 3.5)

project(srv_package)

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

# ament_auto_generate_code()

find_package(rosidl_default_generators REQUIRED)

# 将msg目录下的所有文件列表添加到 interfaces 变量中
file(GLOB interfaces RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} srv/*)

rosidl_generate_interfaces(${PROJECT_NAME}
    ${interfaces}
    DEPENDENCIES sensor_msgs geometry_msgs std_msgs
)
# 用于其他包的依赖
ament_export_dependencies(rosidl_default_runtime)

ament_auto_package()



