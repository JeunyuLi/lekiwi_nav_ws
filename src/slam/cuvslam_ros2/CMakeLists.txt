cmake_minimum_required(VERSION 3.16)
project(cuvslam_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

set(CUVSLAM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../cuVSLAM" CACHE PATH "cuVSLAM source tree")
set(CUVSLAM_LIB "${CUVSLAM_ROOT}/build/bin/libcuvslam.so")
if(NOT EXISTS "${CUVSLAM_LIB}")
  message(FATAL_ERROR "libcuvslam.so not found at ${CUVSLAM_LIB}")
endif()

add_executable(cuvslam_node src/cuvslam_node.cpp)
target_compile_features(cuvslam_node PUBLIC cxx_std_17)
target_include_directories(cuvslam_node PRIVATE
  "${CUVSLAM_ROOT}/libs/cuvslam"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(cuvslam_node "${CUVSLAM_LIB}" ${OpenCV_LIBS})
ament_target_dependencies(cuvslam_node
  rclcpp
  cv_bridge
  message_filters
  tf2_ros
  tf2_geometry_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_srvs
)
set_target_properties(cuvslam_node PROPERTIES
  BUILD_RPATH "${CUVSLAM_ROOT}/build/bin"
  INSTALL_RPATH "${CUVSLAM_ROOT}/build/bin"
)

install(TARGETS cuvslam_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
