add_subdirectory(node)
ament_auto_add_executable(${PROJECT_NAME} main.cpp)
target_link_libraries(${PROJECT_NAME} node)

add_dependencies(${PROJECT_NAME} node)