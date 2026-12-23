cmake_minimum_required(VERSION 3.8)
project(pavlov_mini_calibration)
find_package(ament_cmake REQUIRED)
install(PROGRAMS
  scripts/set_calibration_node.py
  scripts/servo_calibration_node.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY calibration calibration_prev DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
