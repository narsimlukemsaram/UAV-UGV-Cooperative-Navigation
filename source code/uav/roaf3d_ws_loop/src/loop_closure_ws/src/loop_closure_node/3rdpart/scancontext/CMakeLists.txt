cmake_minimum_required(VERSION 3.8)
project(scancontext)

if((${CMAKE_VERSION} VERSION_GREATER_EQUAL "3.12") AND (POLICY CMP0074))
  cmake_policy(SET CMP0074 NEW)
endif()

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++20 -O3")

# find dependencies
find_package(PCL REQUIRED QUIET) # 让 pcap 的报警消失，这东西用不上
find_package(Eigen3 REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/Scancontext.cpp
)
# 链接自己的头文件
target_include_directories(${PROJECT_NAME} PRIVATE
  PUBLIC  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
          $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PRIVATE
  ${PCL_LIBRARIES} Eigen3::Eigen
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)