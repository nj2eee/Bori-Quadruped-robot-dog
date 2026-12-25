# Bori hardware commissioning

Target hardware is Raspberry Pi 5 running ROS 2 Lyrical and a Teensy 4.0 over USB serial. Use the DS3218 Pro positional PWM version. No PCA9685 is used. The firmware and simulation have been built. Physical commissioning is pending.

## Firmware and wiring checks

Install Arduino CLI and the Teensy board package (tested with teensy:avr 1.62.0). From the repository root run `./tools/compile-teensy.sh`. The script uses the bundled SparkFun BNO080/BNO085 library. Set ARDUINO_CLI if needed. Upload the bori_body sketch for Teensy 4.0 in USB Serial mode only after checking the target board with actuator power isolated. The compile script does not flash a board.

| Function | Teensy pins |
|---|---|
| Front left hip1, hip2, knee | 2, 1, 0 |
| Front right | 5, 4, 3 |
| Back left | 8, 7, 6 |
| Back right | 11, 10, 9 |
| BNO085 SDA, SCL | 18, 19 |
| Hall inputs FL, FR, BL, BR | 23, 22, 21, 20 |
| External servo supply enable | 14, active high |

Use a separate regulated supply rated for the specific servos and measured current, a shared signal ground, independent emergency cutoff and a power gate that defaults off at reset. GPIO 14 is logic only. Do not drive a relay coil or servos from the GPIO supply. Check 3.3 V signal levels, pull-ups and gate polarity before connecting power. Loss of torque can collapse the robot. Support the body off the ground throughout commissioning. See [PJRC Servo](https://www.pjrc.com/teensy/td_libs_Servo.html) and [Wire](https://www.pjrc.com/teensy/td_libs_Wire.html).

## Sensors first

Use a stable Linux serial path from /dev/serial/by-id/ when possible. The account needs serial access. The example defaults to /dev/ttyACM0. Use the same ROS environment and LOCALHOST setting in both terminals as in the main README.

```bash
./tools/bori sensors port:=/dev/ttyACM0
# From a second sourced terminal
ros2 topic echo /bori/imu_data --once
ros2 topic echo /bori/contact_detection --once
```

Mount the BNO085 aligned with base_link (X forward, Y left, Z up). Firmware tries 0x4B then 0x4A. Verify level quaternion, positive roll/pitch directions, motion response and data rate. Confirm the contact states change in FL, FR, BL, BR order. The supplied Hall detector assumes active low, ADC value below 400. Adjust to actual sensors. Sensor mode sends DISABLE and refuses enable.

## Calibration and supported bench checks

Copy `bori_bringup/config/calibration.example.json` to `calibration.local.json`. Each joint needs four measured numbers in order:

1. Minimum safe joint angle in radians
2. Maximum safe joint angle in radians
3. Pulse in microseconds at the minimum angle
4. Pulse in microseconds at the maximum angle

Use measured endpoints within the mechanical stops and within 500–2500 microseconds. Reverse pulse direction as needed for mirrored joints. Check each unloaded actuator individually with a servo tester before mounting the horn. Confirm that the belt and hip motion yield the modeled knee angle across travel. The mapping assumes independent linear joints. A coupled transmission needs a different mapping. Never copy the historic .cal numbers or the loopback test values. Verify that standing targets in /bori_sim/joints_control are achievable. Set verified to true only after all 12 mappings are measured. Keep local calibration out of Git.

Stop sensor mode. With the frame supported, an operator at the cutoff and the legs clear, start:

```bash
./tools/bori hardware port:=/dev/ttyACM0 calibration:="$PWD/calibration.local.json"
```

The robot starts disarmed. Verify the standing targets and actual sensor stream. Prepare the disable command before enabling from a separate sourced terminal. The controller must be in stop with no velocity stream. Enabling can move all joints immediately.

```bash
ros2 service call /bori/connect_servos pavlov_mini_msgs/srv/ConnectServos "{connect: false}"
# Only after the supported checks
ros2 service call /bori/connect_servos pavlov_mini_msgs/srv/ConnectServos "{connect: true}"
```

Check the service result. Stop gait holds stance while disable removes power. Test cutoff, stale-data shutdown and loaded joint temperatures before using the manual commands in the main README with /bori replacing /bori_sim. Do not run check_walk.py against hardware.

## USB protocol

115200 baud setting, ASCII lines terminated with LF. The host sends DISABLE, PING and expects PONG,1. CAL carries a zero-based joint index, two angle endpoints, two PWM values, two position endpoints and two limit angles. SET carries a sequence number followed by 12 radians. ENABLE and DISABLE are explicit. Commands require matching ACKs. IMU includes quaternion xyzw, angular velocity and linear acceleration. CONTACT includes four flags. STATUS is diagnostic.

The bridge checks tilt and fresh telemetry, joint names and limits. Firmware stops output after 250 ms without valid commands or 150 ms without fresh orientation in the running loop. Software timeouts cannot protect against every lockup. Verify the independent power cutoff.
