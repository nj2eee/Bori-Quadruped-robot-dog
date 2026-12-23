cmake_minimum_required(VERSION 3.8)
project(pavlov_mini_gazebo_ros2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds urdf mesh_files
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
