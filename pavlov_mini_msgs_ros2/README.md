# Pavlov Mini message interfaces for ROS 2

This package is a separate ROS 2 version of the original `pavlov_mini_msgs` package. The ROS 1 source was left unchanged.

## What changed

- Replaced catkin/message_generation with `ament_cmake` and `rosidl_default_generators`.
- Renamed interface files to ROS 2 CamelCase: `ContactDetection`, `EyesPos`, `FeetPressure`, `RobotState`, `ConnectServos`, `SetFace`, `SetGait`, and `SetMotorCalibration`.
- Qualified `Header` fields as `std_msgs/Header`.
- Preserved the original fields, field types, and service request/response behavior, including the empty `SetFace` response.

## Build in ROS 2 Lyrical

From the ROS 2 workspace root, with ROS 2 Lyrical sourced:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select pavlov_mini_msgs
source install/setup.bash
```

Use generated type names such as `pavlov_mini_msgs/msg/RobotState` and `pavlov_mini_msgs/srv/SetGait`; ROS 1 lowercase interface type names are not retained.
