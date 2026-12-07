cmake_minimum_required(VERSION 3.8)
project(robot_slam_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config rviz2
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/laser_frame_router
  scripts/vins_visual_odom
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
