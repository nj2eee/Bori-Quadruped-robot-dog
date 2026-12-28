> **Archived DS3218 test results.** See the [ST3215-HS report](docs/st3215/README.md) for this branch.

# DS3218 PRO simulation validation

## Speed tests

UTM Ubuntu ARM64, ROS 2 Lyrical, PyBullet 3.2.7. The fastest qualifying mean in [592 trials](tools/ds-results.csv) was **39.68 cm/s**. Each of 74 configurations was tested at eight initial phases. The selected 0.23 s period with 0.66 forward command passed all eight, ranging from 36.83 to 41.13 cm/s. The worst drift was 4.78 cm, maximum tilt 2.44 degrees and largest explicit stopping displacement 5.27 cm. The 0.70 command at the same period passed only four phases. This is a search over a finite grid on level ground.

Three real-time ROS 2 trials at the selected setting covered 2.334, 2.414 and 2.286 m in six seconds (mean 39.08 cm/s). These used the walk check with the fast input, at least 0.8 m travel and at most 10 cm endpoint lateral displacement. All passed command expiry and stop checks. Losing the velocity stream can add 350 ms of driving before deceleration. The explicit stop distances above do not cover this delay. The standard regression run at 0.05 input moved 13.7 cm and passed.

Fixed-step trials use the same C++ gait and Python motor loop as the simulator. Each starts with one second to settle, six seconds forward and two seconds at zero input. Required limits are positive forward travel, finite positions, body height at least 12 cm, tilt at most 15 degrees, absolute heading at most 10 degrees, lateral displacement at most 10 cm, braking displacement at most 12 cm and last-second drift at most 2.5 cm. All four feet must transition at least six times each. Raw results from the previous idealized branch are separate in tools/bori-results.csv.

## Actuator and feedback assumptions

- [DS3218 PRO published specifications](https://aifitlab.com/products/dsservo-ds3218-pro-servo-motor) give 0.12 and 0.10 seconds per 60 degrees at no load, 21 and 23.5 kgf cm at stall, at 5.0 and 6.8 V respectively. The model interpolates angular speed and stall torque at 6.0 V. It assumes a regulated supply, independent 1:1 transmission, 50 Hz PWM, 500–2500 microseconds for 180 degrees and 3 microseconds of command deadband.
- The estimated servo loop requests 32 rad/s per radian of position error, capped by no-load speed. Available motoring torque decreases linearly with measured joint speed. Braking torque is capped by stall torque. The speed curve, gain and gear transmission need bench calibration. No current sag, heating, backlash, sensor noise, mechanical interference within the robot or continuous torque rating is modeled. The 3.494 kg source URDF masses and Bullet inertia diagonals are scaled proportionally to an assumed 2.5 kg. This changes the previous baseline. The speed difference cannot be attributed to balance alone.
- The simulator uses fused orientation and body-frame gyro at 120 Hz for filtered roll and pitch feedback. Vertical corrections are limited to 9 mm per leg using linearized IK. Heading feedback adjusts differential stride during straight travel. The simulator publishes the same orientation and gyro samples on /bori_sim/imu_data. The inner loop runs locally without a ROS round trip. The correction is suspended for choreographed motions. The real BNO085 bridge has no new balance or trick outputs.
- In one reproducible standing test a 100 ms external torque of 1.6 Nm about X and 0.8 Nm about Y produced combined roll/pitch RMS of 0.074 degrees without feedback and 0.041 degrees with feedback over three seconds. This is a small disturbance check. Uneven terrain and strong push recovery remain unverified.

## Actions and reproduction

The four-legged sit held the body at 10.85–10.88 cm during a four-second observation. Each paw registered contact in every 12-sample window despite brief gaps in individual contact readings. The test also verifies rejection of a jump during sitting and recovery to standing. The low gait test measured 27.4 cm forward, 25.8 cm backward and 10.2 cm sideways across separate commands. Body height stayed within 10.6–10.9 cm (rounded) including the turn. The sideways trial drifted about 2 cm backward.

The handshake raises and oscillates one paw. The seated beg shifts support to the rear and raises both front paws. The jump uses a crouch, leg extension, tuck and recovery. No external jump force is applied. The base rose from about 16.0 cm to 18.2 cm with 12 consecutive simulation steps (50 ms) without ground contact in the direct test. The ROS service test confirmed each motion and upright recovery. The recorded GIF is from the direct physics test.

```bash
./tools/bori build
./tools/bori test
./tools/bori verify
source /opt/ros/lyrical/setup.bash
source install/setup.bash
phases=(0 .125 .25 .375 .5 .625 .75 .875)
.venv/bin/python tools/speed_sweep.py --periods .24 .26 .28 --speeds .5 .54 .56 .58 .6 .62 .65 .7 --phases "${phases[@]}"
.venv/bin/python tools/speed_sweep.py --periods .29 .30 .32 --speeds .48 .50 .52 .54 .56 .58 --phases "${phases[@]}"
.venv/bin/python tools/speed_sweep.py --periods .20 .22 .23 .25 --speeds .56 .60 .62 .64 .66 .68 .70 .74 --phases "${phases[@]}"
.venv/bin/python tools/speed_sweep.py --periods .23 --speeds .08 .16 --phases "${phases[@]}"
```

# Original baseline before DS3218 integration

Tested on Ubuntu 26.04 ARM64 in UTM with ROS 2 Lyrical, Python 3.14.4 and PyBullet 3.2.7. Run `./tools/bori build` followed by `./tools/bori test` using the [setup instructions](README.md).

| Check | Observed result |
|---|---|
| Sequential colcon build | All 12 packages built with warnings |
| Python protocol suite | Four tests passed |
| ROS bridge with a pseudo-terminal | Passed simulated initialization, calibration, arming, stale input and joint limit checks. The fault tests deliberately log errors. |
| Headless walking | Passed with 104 mm forward travel. Two earlier runs measured about 102 mm each. |
| Stop and shutdown | Passed command expiry and stop checks. Both simulator and controller exited cleanly. |
| Teensy 4.0 | Compiled on macOS using Teensy 1.62.0 and the bundled SparkFun library with warnings. No firmware flashed. |

The walking test checks all twelve joints, foot contact transitions, body height and tilt. It requests 0.05 m/s forward for six seconds and checks for at least 80 mm of travel, at most 50 mm of lateral drift and less than 25 mm of movement over the final second. The model moved more slowly than requested and drifted about 4 mm in the final second. Treat the command as a gait input, not a calibrated velocity. PyBullet also warns about missing inertia on the static scene's odom_link.

The original test covers open-loop forward walking on a simulated level surface. Turning, slopes, disturbance recovery, GUI rendering and physical walking remain unverified. The virtual serial peer cannot test electrical timing, power, mechanical fit, load capacity, sensor mounting or the independent cutoff. Follow the [bench procedure](firmware/README.md) before any powered trial. Calibration is intentionally incomplete until the physical joints can be measured.
