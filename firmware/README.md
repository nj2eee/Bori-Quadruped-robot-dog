# BORI ST3215-HS • supported bench plan

**Uncommissioned.** Use the [S1 controller and leg designs](../hardware/st3215_hs/README.md). Keep servo power isolated during programming. PWM files and calibration are incompatible. The STM32 display firmware, camera and Pi audio remain separate.

## Firmware and wiring checks

Install Arduino CLI and the Teensy board package (tested with teensy:avr 1.62.0). From the repository root run `./tools/compile-teensy.sh`. The script uses the bundled SparkFun BNO080/BNO085 library. Set ARDUINO_CLI if needed. Upload the bori_body sketch for Teensy 4.0 in USB Serial mode only after checking the target board with actuator power isolated. The compile script does not flash a board.

The Pi communicates over Teensy USB. Serial1 is a 1 Mbps, 8N1 half-duplex TTL bus through U3. Use D0 RX, D1 TX, D2 driver enable, D3 RUN_OK sense and D14 gate request. Set up each disconnected servo individually using the vendor tool. Verify the HS version, unique ID, position mode 0, read responses, single-turn configuration, feedback registers and safe power-up behaviour before combining devices. Do not change EEPROM on a shared bus. Check the [Waveshare documentation](https://docs.waveshare.com/ST3215-HS_Servo_Motor) against the actual units.

Assign hip1, hip2, knee IDs in that order for FL 1–3, FR 4–6, BL 7–9 and BR 10–12. Use a supported fixture, current limiting and an independent cutoff. Power-up may produce torque before software can act. Verify startup unloaded with horns removed. Never depend on the software stop alone.

## Sensors first

Use a stable Linux serial path from /dev/serial/by-id/ when possible. The account needs serial access. The example defaults to /dev/ttyACM0. Use the same ROS environment and LOCALHOST setting in both terminals as in the main README.

```bash
./tools/bori sensors port:=/dev/ttyACM0
# From a second sourced terminal
ros2 topic echo /bori/imu_data --once
ros2 topic echo /bori/contact_detection --once
```

Mount the BNO085 aligned with base_link (X forward, Y left, Z up). Firmware tries 0x4B then 0x4A. Verify level quaternion, positive roll/pitch directions, motion response and data rate. Confirm the contact states change in FL, FR, BL, BR order. The supplied Hall detector assumes active low, ADC value below 400. Adjust to actual sensors. Sensor mode sends DISABLE and refuses enable.

## Calibration

Start with a copy of `bori_bringup/config/calibration.example.json` named `calibration.local.json`. The model field must read ST3215-HS. For each joint, enter minimum and maximum safe radians followed by the two corresponding absolute integer encoder ticks, in that order. Use physically measured limits. Reversed tick endpoints support mirrored joints. Crossing 4095/0, wrapping and spans over half a turn are rejected or unsupported. Re-index the horn if needed. Validate belt ratios, linkage coupling, range and clearances on each joint. Set verified true only after measurement and review. Keep the robot supported with all joints near the first commanded stance.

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

## USB protocol and limits

LF-terminated ASCII at the 115200 USB setting. DISABLE precedes PING. PONG,ST3215-HS prevents a PWM firmware mismatch. STCAL carries the zero-based joint index and the four measured numbers. SET carries a sequence and twelve radians. ENABLE acknowledges a request to power and inspect the bus. Wait for ACTIVE,1 and the ROS armed topic before commanding motion. The service response alone does not confirm torque. DISABLE removes gate power. Loss of torque can collapse the robot.

After 500 ms the firmware requests torque off, checks mode, torque state, position within 100 ticks, voltage, temperature and status before synchronized writes. While running it requests one ID per 10 ms cycle, checks torque and allows up to 400 ticks tracking error. These thresholds, the 60 °C trip and 1000 ticks/s commissioning speed cap need hardware validation. Inspect ACKs and actual motion separately. Hardware does not implement autonomous self-righting or simulated stunts.

The bridge publishes IMU, contact, single-joint encoder positions in radians on `/bori/servo_positions` and arrays [ID, volts, °C, raw current register] on `/bori/servo_feedback`. The current field is an unscaled unsigned register. Verify current sign and scale for your revision. This feedback monitors the servos. It is not a force controller.

Missing feedback, invalid packets, excessive tilt, loss of RUN_OK or stale commands and orientation (250 and 150 ms) drop the gate. Confirm physical cutoff and manual reset with the robot supported before loaded tests. A stalled processor can defeat software timeouts.
