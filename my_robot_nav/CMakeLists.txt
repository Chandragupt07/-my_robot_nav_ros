cmake_minimum_required(VERSION 3.8)
project(my_robot_nav)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/twist_to_stamped.py
    scripts/gesture_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
