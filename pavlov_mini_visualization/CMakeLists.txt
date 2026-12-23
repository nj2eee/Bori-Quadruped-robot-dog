cmake_minimum_required(VERSION 3.8)
project(pavlov_mini_visualization)
find_package(ament_cmake REQUIRED)
install(PROGRAMS
  scripts/pavlov_mini_visualization_node.py
  scripts/manual_velocity_control.py
  scripts/xbox_controller_node.py
  scripts/manual_control.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/settings.py scripts/find_bluetooth_port.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
