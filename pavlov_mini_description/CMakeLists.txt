cmake_minimum_required(VERSION 3.8)
project(pavlov_mini_description)

find_package(ament_cmake REQUIRED)

# Install the robot description, its meshes, the RViz configuration, and
# Blender source models alongside the ROS 2 launch files.
install(DIRECTORY
  launch
  mesh_files
  rviz
  urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.launch" EXCLUDE
)

ament_package()
