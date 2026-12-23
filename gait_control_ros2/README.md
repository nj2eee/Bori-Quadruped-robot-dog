# Pavlov Mini gait controller for ROS 2

This is a separate ROS 2 package named `gait_control_ros2`; the original ROS 1 `gait_control` remains unchanged. It reuses the original gait and sequence data, Eigen-based controller code, and a local qpOASES library build. It depends on the separate ROS 2 `pavlov_mini_msgs` package.

## Build in ROS 2 Lyrical

Place this directory and `pavlov_mini_msgs_ros2` in the same ROS 2 workspace `src/` directory, source ROS 2 Lyrical, then run:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to gait_control_ros2
source install/setup.bash
```

## Validation

`colcon build --packages-up-to gait_control_ros2` succeeded in the Ubuntu 26.04 ROS 2 Lyrical VM. The build compiled the controller and its `pavlov_mini_msgs` dependency. It emitted non-fatal deprecation warnings for the URDF and ament-index/rclcpp APIs, plus vendored qpOASES warnings.

This was a compile check only. The controller was not launched, and no simulation or robot hardware was tested.

Run the controller with the single-node launch file after the ROS 2 description package is available:

```bash
ros2 launch gait_control_ros2 gait_control.launch.py
```

`robot_name`, `urdf_path`, and `legs_format` are node parameters. Gait and sequence directories default to the installed package share directory and can be overridden in launch parameters.

## Port notes

- ROS 1 message and service types use the generated ROS 2 `msg`/`srv` interfaces.
- The former catkin-only qpOASES dependency is built locally from its vendored source; its LGPL license is retained in `vendor/qpOASES/LICENSE`.
- Original ROS 1 launch files are kept under `launch_ros1/` for reference; the new launch file starts only this controller. Launches that include other Pavlov ROS 1 packages still require those packages to be ported.
- No gait simulation, servo hardware, or robot runtime test is implied by a successful compile.

The source package's license metadata remains `TODO`, as it did in ROS 1; confirm the project's license before release.
