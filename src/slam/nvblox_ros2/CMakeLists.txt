cmake_minimum_required(VERSION 3.8)
project(nvblox_ros2 LANGUAGES CXX CUDA)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
# nvblox 的导出目标引用 glog::glog 和 gflags_nothreads_static。
# 头文件模板会在本节点里实例化，所以要链上 init 脚本拷到 deps 的静态库。
find_package(CUDAToolkit REQUIRED)
set(_nvblox_prefix "${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/nvblox")
if(NOT TARGET gflags_nothreads_static)
  add_library(gflags_nothreads_static STATIC IMPORTED)
  set_target_properties(gflags_nothreads_static PROPERTIES
    IMPORTED_LOCATION "${_nvblox_prefix}/lib/libgflags_nothreads.a")
endif()
if(NOT TARGET glog::glog)
  add_library(glog::glog STATIC IMPORTED)
  set_target_properties(glog::glog PROPERTIES
    IMPORTED_LOCATION "${_nvblox_prefix}/lib/libglog.a"
    INTERFACE_LINK_LIBRARIES gflags_nothreads_static)
endif()
find_package(nvblox REQUIRED HINTS ${_nvblox_prefix})

add_executable(nvblox_node src/nvblox_node.cpp)
target_compile_features(nvblox_node PUBLIC cxx_std_17)
ament_target_dependencies(nvblox_node
  rclcpp
  message_filters
  tf2_ros
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  std_srvs)
# Ubuntu 的链接器默认 --as-needed，会丢掉只被 libnvblox_lib.so 引用的 -lunwind。
target_link_libraries(nvblox_node nvblox::nvblox_lib
  "-Wl,--no-as-needed" unwind "-Wl,--as-needed")

set(_nvblox_lib_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/nvblox/lib")
set_target_properties(nvblox_node PROPERTIES
  BUILD_RPATH "${_nvblox_lib_dir}"
  INSTALL_RPATH "${_nvblox_lib_dir}")

install(TARGETS nvblox_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
