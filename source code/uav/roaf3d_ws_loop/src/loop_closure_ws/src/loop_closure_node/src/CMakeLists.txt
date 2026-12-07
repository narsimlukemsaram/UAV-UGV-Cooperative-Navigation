get_filename_component(parent_path ${CMAKE_CURRENT_SOURCE_DIR} DIRECTORY)

##### gps_transformer #####
add_library(gps_transformer STATIC
  gps_transformer.cpp
)
target_include_directories(gps_transformer PUBLIC
  $<BUILD_INTERFACE:${parent_path}/include>
)
target_link_libraries(gps_transformer
  Eigen3::Eigen
)
#########################

##### loop_detector #####
ament_auto_add_library(loop_detector_lib
  loop_detector.cpp
)
target_include_directories(loop_detector_lib PUBLIC
  $<BUILD_INTERFACE:${parent_path}/include>
  $<INSTALL_INTERFACE:include/>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(loop_detector_lib
  scancontext
  gtsam
  OpenMP::OpenMP_CXX
  ${PCL_LIBRARIES} 
  Eigen3::Eigen
)
###########################

##### loop_closure_lib ####
ament_auto_add_library(loop_closure_lib
  loop_closure_node.cpp
)
target_include_directories(loop_closure_lib PUBLIC
  $<BUILD_INTERFACE:${parent_path}/include>
  $<INSTALL_INTERFACE:include/>
  # ${parent_path}/3rdpart/quatro/include
  # ${parent_path}/3rdpart/scancontext/include
)
target_link_libraries(loop_closure_lib 
  gps_transformer
  loop_detector_lib
)