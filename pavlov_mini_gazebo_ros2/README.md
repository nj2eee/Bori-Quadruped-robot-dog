# Pavlov Mini Gazebo Sim (ROS 2)

A separate ROS 2 package porting the original `pavlov_mini_gazebo/launch/maze.launch` to Gazebo Sim Jetty. It starts a self-contained flat world (physics, ground plane, sun) and spawns the Pavlov Mini URDF at 0.25 m. The URDF and its DAE meshes are packaged together so the model can be resolved inside the VM. The original ROS 1 Gazebo package is untouched.

## Build and run

Place this package in `~/ros2_ws/src`, source ROS 2 Lyrical, then run:

```bash
cd ~/ros2_ws
colcon build --packages-select pavlov_mini_gazebo_ros2
source install/setup.bash
ros2 launch pavlov_mini_gazebo_ros2 maze.launch.py
```

## Test scope

This is a passive physics/spawn test: Gazebo Sim runs gravity and collisions and the robot can settle onto the floor. It does not yet drive the ROS 2 gait controller or provide simulated IMU/contact feedback. Walking in physics still needs a ROS 2 actuator/sensor bridge or `gz_ros2_control` integration. The existing ROS 1 `maze.world` contains only the ground plane and sun; it has no maze obstacles. The source package license remains marked `TODO`.
