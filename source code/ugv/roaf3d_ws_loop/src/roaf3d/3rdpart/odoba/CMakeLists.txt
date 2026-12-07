cmake_minimum_required(VERSION 3.8)
project(odoba)

if((${CMAKE_VERSION} VERSION_GREATER_EQUAL "3.12") AND (POLICY CMP0074))
  cmake_policy(SET CMP0074 NEW)
endif()

option(OPT_DEBUG_INFO "odoba will generate debug info if turn on" OFF)

# find dependencies
find_package(PCL REQUIRED QUIET) # 让 pcap 的报警消失，这东西用不上
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

add_subdirectory(odoba)

include(GNUInstallDirs)
install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}-config
  RUNTIME DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}
)

install(
  EXPORT ${PROJECT_NAME}-config
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
)

install(
  DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)