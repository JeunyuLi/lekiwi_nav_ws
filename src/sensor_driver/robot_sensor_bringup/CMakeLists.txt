cmake_minimum_required(VERSION 3.8)
project(robot_sensor_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

ament_python_install_package(${PROJECT_NAME})

add_executable(camera_imu_merger src/camera_imu_merger.cpp)
target_include_directories(camera_imu_merger PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(camera_imu_merger rclcpp sensor_msgs)

add_executable(static_tf_publisher src/static_tf_publisher.cpp)
ament_target_dependencies(static_tf_publisher rclcpp geometry_msgs tf2 tf2_ros)

install(TARGETS camera_imu_merger static_tf_publisher
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_imu_sync test/test_imu_sync.cpp)
  target_include_directories(test_imu_sync PUBLIC include)
  ament_add_gtest(test_static_tf test/test_static_tf.cpp)
  ament_target_dependencies(test_static_tf tf2)
  ament_add_pytest_test(robot_sensor_bringup_tests test)
endif()

ament_package()
