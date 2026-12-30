# DS3218 motion safeguards

The fast trot remains a simulation experiment. Hardware keeps the 0.06 m/s forward, 0.03 m/s lateral and 0.25 rad/s yaw command caps. Actual travel depends on traction and joint response. No added hardware is required for the software changes.

## What changes in ROS

- The gait controller requires fresh, stamped base_link IMU and four contact states for walking. Starting requires at least two debounced contacts. Stale data, 150 ms without support, invalid orientation or raw tilt above about 21.6° cancel walking. Request walk again after the condition clears. A gait stop settles toward stance and can leave servos energized.
- A 35 ms low-pass filter smooths roll, pitch and angular rates. Filtered tilt above 6° or predicted tilt over 9.2° at 55 ms reduces speed for at least 0.8 s. The raw tilt check remains independent. The forward limit becomes 0.14 m/s in the simulator or 0.03 m/s on hardware. Lateral and turn commands scale with the forward command.
- The hardware controller adjusts foot height by at most 8 mm including up to 2 mm of downward correction during stance for a missing contact with two other feet supporting. Check Hall polarity, FL/FR/BL/BR order and IMU mounting before enabling. The Hall signals indicate contact only.
- Each hardware joint target uses a 4 rad/s slew stage and 40 ms smoothing stage after the initial standing reference. The nominal command acceleration bound is 200 rad/s². This cannot detect a jam, limit startup travel from an unknown pose or measure actual shaft motion. Keep calibration, travel limits and independent cutoff checks.
- Rough terrain messages trigger slower movement. With calibrated camera assistance enabled, stairs, grades above 8°, invalid views and stale data still stop walking. Without camera input the IMU detects body disturbances only. Course mode uses the guarded velocity with its own simulated foot planner.
- A provisional duty timer counts one unit per moving second, three for fast requests before derating or high pack load/low voltage during motion. It removes half a unit per stationary second. At 120 units speed is limited. At 180 it cancels walking until the count falls to 60, then requires a fresh walk request. Holding stance can still heat motors. Restarting the process clears the timer. This is **not a temperature measurement or validated thermal model**.
- Inspect `motion_guard` and `guarded_vel` under /bori or /bori_sim. Simulation tricks and direct joint publishers outside the gait controller do not acquire its command filters.

## Optional pack monitoring

Leave `pack_limit_a:=0.0` (default) without a fitted, verified INA226. No live battery or current inference is made from PWM. Firmware checks the existing 0x40 device ID on startup and reads bus voltage and signed shunt voltage at up to 20 Hz. The [TI INA226 register scales](https://www.ti.com/lit/ds/symlink/ina226.pdf) assume 1.25 mV per bus count and 2.5 µV per shunt count. This implementation requires the [specified 1 mΩ shunt](hardware/bori_hybrid/README.md). The bridge converts POWER,V,A to BatteryState with negative discharge current. Verify voltage, shunt, polarity and calibration independently with servos disconnected before enabling. Update the bridge before installing the optional firmware.

Only use a positive limit based on verified continuous ratings for the actual pack and distribution system. With monitoring enabled the controller slows below 10.8 V or above 80% of the limit, clearing above 11.1 V and below 70%. At or below 10.2 V, above 12.7 V, at the absolute current limit or after 150 ms of missing telemetry, walking is inhibited and the bridge refuses arming or disarms. Power loss can collapse the robot. Support it during tests. These provisional 3S thresholds cannot detect individual cell undervoltage, regulator droop, fast spikes or individual servo overload. Retain independent electrical protection.

## Repeat the PyBullet checks

Build with `./tools/bori build`. Use a separate, unused ROS domain and a sourced ROS environment in both shells. For the hardware-profile test use the following launch in one shell.

```bash
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./tools/bori sim hardware_profile:=true pack_limit_a:=10.0
```

In the other shell use the same domain and Python environment. The 10 A value is a synthetic test fixture only.

```bash
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/test_guard_ros.py
```

Stop that simulation before testing the flat trot with `./tools/bori sim` on another domain and `python3 bori_bringup/scripts/check_walk.py --run`. The unit test can run independently with `g++ -std=c++17 -Igait_control_ros2/include tools/test_motion_guard.cpp -o /tmp/test_guard && /tmp/test_guard`.

## Previous UTM results at b447c00

See the [latest stress retest](stress-results/README.md) for the revised gait, heading feedback and ball tracking checks.

Ubuntu ARM64, ROS 2 Lyrical, PyBullet DIRECT, standard DS3218 model at 6 V and 2.5 kg. Tests used the rebuilt controller and source simulator with existing ROS dependencies. One overlapping trial mixed two publishers on the same domain and failed the timeout check. Both overlapping results were discarded. The final runs below ran sequentially with separate domains for the two profiles.

| Six-second flat run | Travel | Mean speed | Peak tilt | Stable stop |
|---|---:|---:|---:|---|
| 1 | 2.149 m | 0.3582 m/s | 2.15° | Pass |
| 2 | 1.975 m | 0.3291 m/s | 2.47° | Pass |
| 3 | 2.067 m | 0.3446 m/s | 2.12° | Pass |

- Hardware profile with the simulator's extra balance disabled traveled 0.0571 m in 3 s at a command of 0.06 m/s. Injected low voltage, elevated current and downhill classification each reduced the command to 0.03 m/s. Critical voltage, current and missing telemetry stopped the command and required a new walk request.
- Moving board with ROS IMU correction reduced peak roll from 12.18° to 8.27° and pitch from 15.33° to 10.24° over 1,400 IMU samples. Camera replay passed stairs, steep grade, loss of view and stale IMU checks. No physical stair climb was tested.
- The C++ filter, contact, tilt, duty and power checks, nine keyboard tests, five protocol tests and Linux serial loopback passed. Teensy 4.0 firmware compiled on macOS. No firmware was flashed. Pack data were synthetic and no physical speed, temperature, power or protection performance was measured.
