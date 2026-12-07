add_library(${PROJECT_NAME} SHARED
  odom.cpp
  odom_impl.cpp
  imu_processor.cpp
  localmap_manager.cpp
  ikf.cpp
)

if(OPT_DEBUG_INFO)
message("Odoba will generate debug info will processing")
target_compile_definitions(${PROJECT_NAME} 
  PRIVATE DEBUG_INFO
)
endif(OPT_DEBUG_INFO)

target_compile_options(${PROJECT_NAME}
  PUBLIC -std=c++17
  PRIVATE -O3
)
target_include_directories(${PROJECT_NAME}
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..
  PUBLIC  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include/>
          $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
          ${PCL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}
  PRIVATE OpenMP::OpenMP_CXX ${PCL_LIBRARIES} Eigen3::Eigen
)