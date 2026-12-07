ament_auto_add_library(node
  roaf3d_node.cpp
)

if(OPT_PUB_FULL_TOPIC)
message("Node will publish full topic")
target_compile_definitions(node
  PRIVATE PUB_FULL_TOPIC
)
endif(OPT_PUB_FULL_TOPIC)

if(OPT_PUB_DEBUG)
message("Node will publish debug info")
target_compile_definitions(node
  PRIVATE PUB_DEBUG
)
endif(OPT_PUB_DEBUG)

if(OPT_PX4_ROS2)
message("odom msg type will be px4_msgs::msg::VehicleOdometry")
target_compile_definitions(node
  PRIVATE PUB_PX4_ROS2
)
endif(OPT_PX4_ROS2)

target_include_directories(node
  PUBLIC ${PCL_INCLUDE_DIRS}
)
target_link_libraries(node 
  odoba ${PCL_LIBRARIES} Eigen3::Eigen
)