# Bori quadruped on ROS 2 Lyrical

## Predictive recovery in simulation

This branch adds simulated fall protection. The Raspberry Pi results below apply to the DS3218 baseline only.

[Controller designs, quote-only Gerbers and IMU mounting](hardware/BORI.md)

### Raspberry Pi 5 baseline

Ubuntu 26.04 ARM64, ROS 2 Lyrical, 4 GB RAM and PyBullet 3.2.7. The DS3218 checkout at `073ebc1` with the look-up test correction built 12 packages. The project test scripts passed 31 unit tests, nine keyboard tests, serial loopback, 0.132 m forward travel with stable stop, simulated disturbance rejection and emotes. Plain `colcon test` discovered zero tests.

After the dependencies below are installed, use a foreground Bash shell. On this Pi the native GUI failed during a contact query. The separate keyboard viewer worked.

```bash
MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 ./tools/bori build
./tools/bori test
./tools/bori verify
./tools/bori drive
```

The viewer needs a graphical session. Press T to stand after auto-rest. Keep hardware disarmed until physical calibration and protection checks are complete.

This branch combines Bori's ROS 2 packages with Pavlov Mini geometry, inverse kinematics, print files and electronics references. The default launch runs PyBullet with **no serial port or motor output**. Physical bring-up is separate and requires measured calibration.

## Rev A reference design

[KiCad 10 project, render, BOM and external wiring](hardware/bori_pwm/README.md) for the Teensy 4.0 and twelve DS3218 PRO servos. Both converters remain external. Revision A is a review prototype pending fuse selection and physical validation.

## Predictive bracing and automatic recovery

![BORI recovering in PyBullet after a lateral push](docs/bori-recovery.gif)

The PyBullet simulator automatically interrupts driving and tricks when it detects a fall.
This works in pilot, listen, ball and course modes. The separate stationary twist
experiments and the physical servo bridge remain unchanged. Follow state changes
on `/bori_sim/recovery` in the simulator's ROS domain.

* **Predict** — project tilt 140 ms ahead using the simulated IMU orientation
  and body angular velocity. Brace when tilt reaches 9° and its projection reaches
  28° for 25 ms, or immediately at 36°. Intentional emotes use a separate 70°
  cutoff to accommodate moves such as begging. This is a threshold controller,
  not an MPC solver.
* **Recover** — stop walking, cancel ball tracking and voice motion, fold the legs
  and wait for rotation to settle. If inverted, rock onto a side. Sweep the legs
  according to measured roll direction, then check posture again before rising.
* **Verify** — require all four feet (50 ms contact filtering), tilt below 7°
  and angular speed below 0.45 rad/s for 400 ms before releasing control.
  Release held movement keys before driving again.
* **Abort** — Space or a recognized voice “stop” during recovery latches
  `assist`. The same fallback holds a tuck if recovery takes over nine seconds
  of simulated time or runs out of attempts (up to two rocks and two sweeps).
  Restart the simulation to reset the latch, or reload a course checkpoint.

### Reproduce the UTM tests

From the checkout with the simulation dependencies installed, in Ubuntu:

```bash
./tools/bori build --packages-select pavlov_mini_pybullet
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
.venv/bin/python tools/test_recovery.py
.venv/bin/python tools/recovery_demo.py --gif /tmp/bori-recovery.gif
.venv/bin/python tools/test_actions.py
```

The replay uses the ROS node in PyBullet DIRECT mode. It applies an 8 N·m
roll torque for 100 ms, then leaves the robot to recover on motor commands alone.
Peak tilt reached 178°. The node remained upright for another second after
verification. GIF export needs Pillow and DejaVu Sans.

On the flat plane at 2.5 kg and 6 V, all 15 roll initializations (±75°, ±90°,
±105°, ±125°, ±140°, ±160°, ±170° and 180°) and six signed disturbances
(±6, ±7 and ±8 N·m for 100 ms) finished upright. The initial poses settle
under gravity for one second before detection starts. At ±6 N·m the guarded
runs peaked at about 39° and 40° versus over 174° without protection.
Stronger pushes still caused falls. These deterministic trials were used to
tune the maneuver. They do not establish a general success rate.

**Simulation only.** The model uses ideal IMU samples, simulated foot switches
and simplified collision geometry without self-collision enforcement. Tilt
alone cannot distinguish a stationary overturned robot from one held upside
down. Nose or tail landings, slopes, obstacles, real joint clearance, servo
heating and battery sag remain unvalidated. Do not replay these angles on hardware.

## Offline voice control in PyBullet

Forward the HP Webcam 1300 USB device to Ubuntu in UTM. Run these setup steps once
from the built Lyrical workspace with its existing simulation virtual environment.
The [small English Vosk model](https://alphacephei.com/vosk/models) stays on the guest.

```bash
sudo apt install alsa-utils curl unzip
.venv/bin/python -m pip install vosk==0.3.45
dir="$HOME/.local/share/bori"
mkdir -p "$dir"
curl -fL https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip -o "$dir/vosk.zip"
echo "30f26242c4eb449f948e42cb302dd7a686cb29a3423a8367f99ff41780942498  $dir/vosk.zip" | sha256sum -c - && unzip -qn "$dir/vosk.zip" -d "$dir"
./tools/bori build --packages-select bori_bringup pavlov_mini_pybullet
```

Start **one** simulator with `./tools/bori listen`. This enables the dual-eye preview,
sound effects and local 16 kHz mono capture. The default ALSA input is
`plughw:CARD=H1300,DEV=0`. Check `arecord -l` and set `BORI_MIC` if the card ID differs.
No audio is saved or uploaded. Logs contain accepted command names. Stop the launch
with Ctrl+C, or use `systemctl --user stop bori-keyboard` for the UTM demo service.
Use `./tools/bori pilot` to drive without the microphone.

Say **Hey BORI, sit down** in one phrase, or say **Hey BORI**, wait for the large
eyes and chirp, then finish one command within five seconds. Speak clearly
and leave a pause between commands. This is a limited English vocabulary.

| Phrase | Behavior |
| --- | --- |
| Stop (no wake needed) | Stop walking or tracking and cancel pending poses. An emote already underway finishes. |
| Stand up | Rise from the seated position. |
| Sit / sit down / go to rest | Sit on four legs. Automatic idle sleep remains enabled. |
| Walk forward | Keep walking until you say **stop**. Stay ready to press Space if recognition misses it. |
| Move backward / move left / move right | Reverse or sidestep for 1.6 seconds. |
| Turn around | Turn left approximately 180° using simulated IMU heading, with a 25-second timeout. |
| Look up | Tilt the body nose-up briefly and return to level. |
| Play dead | Crouch on all four feet with X eyes. Say “Hey BORI, stand up” to rise. |
| Come forward / turn left / turn right | Move for up to 1.6 seconds from a steady standing pose. |
| Shake hands / beg / dance | Perform the existing emote from standing. |
| Find the ball / leave the ball | Start or cancel yellow ball tracking in the simulated camera. |
| Good morning / hello BORI | Hearts and a trill. “Hello BORI” also works alone as a greeting. |
| Be quiet / speak | Mute or restore BORI’s sounds. Voice recognition stays on. |

Start movement from a steady standing pose. Say **stop** before switching from continuous walking to a new pose or direction. Movement keys override spoken driving. Space stops driving. The microphone
heartbeat expires after 1.5 seconds without updates, cancelling voice-driven
walking and tracking. The listener restarts after a capture failure and requires a fresh wake phrase. Use the keyboard if speech is missed. Recognition can
misfire in noise. Voice is confined to the simulation and is not an emergency stop.
The hardware launch does not enable voice or send speech commands to servos.

## Yellow ball tracking

[Watch the two PyBullet trials](docs/ball-tracking.mp4) · [Compare the robot and camera views](docs/ball-tracking.png)

In the recorded simulation, the closest gap between the robot and the ball was about 23 cm at each stop. The replay uses sampled frames. Physical stopping distance depends on the camera, ball and gait calibration.

Run `./tools/bori ball` in Ubuntu to start the flat PyBullet demo automatically. The regular `./tools/bori pilot` starts in manual mode. While standing still click PyBullet and tap **L** to toggle tracking. **R** puts the simulated ball outside the camera view again. **Space** stops tracking. Manual movement keys also cancel it. Use **T** to stand first if seated. The simulated button is also accessible through the ROS 2 SetBool service `/bori_sim/track_ball`. No physical gamepad binding is assumed.

The simulated ball is 70 mm across. The tracker sees only a face-mounted RGB frame. It thresholds yellow in HSV and filters by shape, tolerating dark prints. After a short loss it turns in place toward the last sighting and keeps scanning. It waits for two detections before approaching. It slows down near the target, stops when the diameter reaches 18% of frame width and resumes below 14.76%. This assumes one ball on an unobstructed flat floor. The policy cannot tell identical yellow objects apart, detect cliffs or plan around obstacles.

### HP webcam

Run `python3 tools/ball_camera.py --camera 0` with OpenCV for a **preview only**. Press **L** to show the proposed commands. Space cancels and Esc exits. The preview does not connect to ROS. Mount the webcam so the ball stays fully in view at the desired stop point. Use the actual ball to calibrate `--stop-fraction` (diameter in pixels divided by image width). Test under the intended lighting. A camera that is covered can look like an empty floor.

The optional `--drive` path is unverified on physical hardware. Use only after [hardware commissioning](firmware/README.md), supported bench tests, independent cutoff checks and camera calibration. It requires a supervised clear area, a sourced ROS environment, an already manually armed /bori bridge, level IMU, the standard gait controller and exclusive camera and velocity access. Do not combine with terrain camera mode or another pilot. This tool cannot arm servos. L requests walking, capped at 0.04 m/s and 0.2 rad/s. Stopping the gait holds stance. It does not disconnect servo power. A camera read failure exits, stale frames or telemetry cancel pursuit, and the existing velocity timeout still applies.

With the ROS workspace sourced, run `.venv/bin/python tools/check_ball.py /tmp/ball.png` for a headless two-trial PyBullet test on ROS domain 98. An optional second output path ending in .mp4 records a diagnostic replay with an H.264-capable OpenCV build. `tools/test_ball_tracker.py` exercises synthetic images. `tools/test_ball_drive.py` checks ROS interlocks with mock inputs on domain 97.

## Voice and OLED expressions

Pilot and course play short expression sounds automatically. Press **M** while standing to start the music and stars. The dance begins one second later. Use `BORI_AUDIO=false ./tools/bori pilot` for silent operation. See [volume, Pi setup and playback tests](docs/voice.md).

## Dual OLED eyes

After rebuilding, `./tools/bori pilot` and `./tools/bori course` open a companion preview using the same eye renderer as the Black Pill. Click the PyBullet window and tap **T** for hearts or **M** for stars while standing still. X eyes indicate half a second with all four feet clear. See [wiring, build, USB and tests](firmware/bori_face/README.md).

![BORI dual OLED expressions rendered from firmware](docs/bori-eyes.gif)

### Rest and terrain reactions

Tap **T** on flat ground or leave BORI standing still for 60 seconds to trigger the same rest sequence. The OLED eyes glance around between pulsing hearts, with occasional coos, peeps or trills. These expressions never move the body. After five minutes in rest, the eyes close and the chatter stops. Tap **T** to stand up. Sleep leaves the controller and monitoring running.

![Worried eyes when the camera reports a slope or stairs](docs/bori-worried.gif)

The Pi uses the calibrated HP camera for motion and terrain cues. The simulation uses random glances and a synthetic course preview.

## Bori Live on macOS

[Build and run the HP Webcam 1300 preview](tools/hp_mac/README.md) directly on a Mac. Click the detection button or press **D** to pause or resume OpenCV while the camera stays live. This preview runs locally and has no connection to the ROS 2 gait controller.

## HP Webcam 1300 and BNO085 on the Pi

[Calibration, operating limits and test results](docs/hp-imu.md) cover the optional ROS 2 controller. It estimates slope on a straight test lane with visible parallel borders, flags repeated step edges, and trims leg extension from BNO085 roll, pitch and angular velocity. Stair candidates stop walking. Physical validation is pending. The earlier PyBullet course uses privileged terrain data and cannot predict this controller’s hardware performance.

## DS3218 PRO and simulated IMU balance

The Bori simulator now runs on an open plane with 12 modeled DS3218 PRO actuators. The measured speed depends on an assumed 2.5 kg mass, 6 V supply and ideal fused IMU. See [validation and limitations](VALIDATION.md). The firmware and hardware movement limits are unchanged.

![Bori performing a handshake, seated beg and small hop in PyBullet](docs/bori-actions.gif)

## Ubuntu 26.04 quick start

Start with ROS 2 Lyrical and colcon installed, in a fresh Bash session without another Pavlov workspace sourced. Clone once into a new directory.

```bash
git clone -b bori-predictive-recovery https://github.com/nj2eee/Bori-Quadruped-robot-dog.git bori
cd bori
source /opt/ros/lyrical/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-venv python3-dev build-essential \
  python3-pygame python3-opencv python3-numpy python3-scipy python3-serial libeigen3-dev ros-lyrical-eigen3-cmake-module \
  ros-lyrical-urdf ros-lyrical-tf2-eigen ros-lyrical-tf2-geometry-msgs \
  ros-lyrical-tf2-ros ros-lyrical-ros-base ros-lyrical-joy
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r tools/simulation-requirements.txt
./tools/bori build
./tools/bori test
```

If PyBullet is already installed in a compatible virtual environment, skip both venv commands and set `export BORI_PYTHON=/absolute/path/to/venv/bin/python`. Its interpreter must import pybullet, scipy and rclpy. PyBullet may compile from source. The build defaults to one compiler job for small machines. For just the walking packages use `./tools/bori build --packages-up-to bori_bringup`.

**Test** runs protocol checks, a Linux virtual serial link, and headless physics on a separate local ROS domain (83 by default, override with BORI_TEST_DOMAIN). The two bridge error messages during the loopback test are deliberate fault injections. Run `./tools/bori verify` for keyboard tests, motion checks, an IMU disturbance test and ROS trick commands. See [validation](VALIDATION.md).

## Rest and stand in the twist simulations

In both `./tools/bori twist` and `./tools/bori look`, tap **T** or the controller's **B / Circle** (east face button, SDL index 1) to rest. Bori cancels the current turn or replay, eases back to center, then lowers all four legs over 1.2 simulation seconds. The low pose holds with IMU correction enabled. It is a powered posture, not a servo shutdown.

Tap the same button again to stand. Center both sticks or release the twist keys after standing to resume control. **Space** cancels a twist without requesting a change of height. The rest toggle is simulation-only.

## Pavlov Mini looking-around experiment

Run `./tools/bori look` in Ubuntu for the wider **simulation-only** motion on ROS domain 94. It plays once after settling if no joystick has sent data. Press **L** from center to replay. **Space** or any non-rest gamepad button cancels and smoothly recenters. With no gamepad, hold **Z** or **X** to twist manually. When a controller is present, center both sticks first, then move the horizontal sticks in opposite directions. The weaker stick sets the yaw magnitude. Release to center. Manual control commands yaw only. Use the replay for the combined nose lift and shake.

![Bori performing the adapted Pavlov Mini sequence in PyBullet](docs/pavlov-look.gif)

This uses the 101 poses in [Pavlov Mini's no.sequence](gait_control_ros2/sequences/no.sequence). The original ROS 1 sequence handler adds each yaw increment to the current heading. Bori integrates the increments into a reference curve, scales the whole curve to a 12° command limit and smooths the original pitch and yaw timings. The IMU corrects pitch relative to the requested pose. The rigid-body inverse transform computes all four leg targets together. The experimental stance places each paw 45 mm outboard of its hip reference. The original Xbox controller used one angular velocity axis for yaw. Bori uses the paired sticks described below.

In one UTM simulation, replay reached +10.21° and −11.89° yaw with 15.03° nose lift. The simulated feet shifted up to 9.23 mm and as few as two paws reported contact at once. **This fails the 5 mm and continuous four-paw criteria.** No physical servo commands are enabled. Keep using `./tools/bori twist` for the narrower motion. The larger command limit is an experiment, not a measured mechanical maximum.

With the workspace built and sourced, run `.venv/bin/python tools/test_look.py` to measure replay and cancellation. Run `.venv/bin/python tools/check_twist_ros.py --look` without a gamepad to inject synthetic ROS Joy messages and check the manual mode, reversal, button cancel, input loss, rest and stand. These checks do not test a USB gamepad or real motor loading.

## Coordinated twist in PyBullet

After building, run `./tools/bori twist` on the Ubuntu desktop. This launches a stationary simulation on ROS domain 92 with the ROS joy package. It has no walking controller or hardware bridge. Center both sticks for the first second. The SDL game controller node sends horizontal left and right axes 0 and 2 to `/bori_sim/twist_joy`, positive left.

| Front (left stick) | Rear (right stick) | Response |
|---|---|---|
| Left | Right | Nose left, rear right |
| Right | Left | Nose right, rear left |
| Centered or same direction | Any non-opposing input | Return to center |

The weaker deflection after a 12% dead zone sets the magnitude. One filtered yaw target rotates the entire chassis about its center with no commanded translation. All 12 joint targets are calculated together from the same four planted foot references. The yaw command is limited to ±3.8° and its ramp to 10°/s. IMU roll and pitch corrections remain active. Servo lag, compliance and slip can still cause tracking errors.

**Space** or any non-rest gamepad button requests a smooth return to neutral. After a button press, invalid input, excessive tilt, vertical stick deflection over 30% or a joystick stream gap over 200 ms, center both sticks before trying again. With no gamepad messages since startup, hold **Z** or **X** for keyboard emulation and release to center. Restart this experiment to restore keyboard emulation after using a gamepad.

To repeat the tests after sourcing ROS and install/setup.bash, run `.venv/bin/python tools/test_twist.py` and `.venv/bin/python tools/check_twist_ros.py` without a gamepad. The first test uses four physics substeps per 240 Hz tick to reduce standing drift. The second sends synthetic joystick messages on isolated ROS domain 93. Neither qualifies physical joint clearances, horn loads, servo heating or stall risk. Twisting is disabled in hardware mode.

## Terrain course in UTM

Run `./tools/bori course` from the Ubuntu desktop. Click the Bullet Physics window. This is a separate simulation on ROS domain 91. The original flat-ground `pilot` remains available.

![PyBullet course overview](docs/course.png)

| Lane | Start | Downhill or reverse start |
|---|---|---|
| Teal · 5° ramp | 1 | 6 |
| Blue · 12° ramp | 2 | 7 |
| Yellow · six 8 mm steps | 3 | 8 |
| Orange · six 20 mm steps | 4 | 9 |
| Violet · 8° cross slope | 5 | 0 |

Release movement keys before switching lanes. Number keys place Bori at the selected checkpoint facing the test direction. **R** retries that checkpoint. Hold **W** to move. Release and press again after 30 seconds on the course. **Space** stops motion. **Ctrl+W** shortens the stride. Course mode caps **Shift+W** at the normal terrain walk. Use **pilot** for flat-ground running.

Press **P** to put Bori on the moving board for 14 simulation seconds. It pitches 15° and rolls 12° in separate cycles. Press **P** again to replay or a number key to resume walking on a lane. Walking and tricks are disabled on the board.

![Moving board and measured body angle in PyBullet](docs/bori-level.gif)

### Terrain gait and leveling

The course uses a 240 ms diagonal gait with 55 mm stride and up to 35 mm paw lift. Each PWM update samples ground height under four planned paw locations. The legs shorten on higher ground and extend on lower ground to target a horizontal torso. IMU feedback corrects residual tilt and heading. The ROS velocity inputs scale stride, so they do not specify measured ground speed. This controller generates joint targets in the simulator only. Real hardware would need foothold sensing or estimation in addition to the BNO085.

UTM PyBullet DIRECT results with the 2.5 kg model at 6 V, one normal-speed run per route. Peak angles are absolute world-frame values after one second of settling. Each crossing includes braking and one second to settle.

| Route | Travel | Peak roll | Peak pitch |
|---|---:|---:|---:|
| 5° up and down | 3.94 m | 1.76° | 2.12° |
| 12° up and down | 3.93 m | 2.12° | 2.62° |
| 8 mm stairs up and down | 3.94 m | 2.37° | 2.69° |
| 20 mm stairs up and down | 3.94 m | 4.65° | 6.49° |
| 8° bank forward | 3.93 m | 3.33° | 3.25° |
| 8° bank reverse start | 3.93 m | 3.78° | 3.49° |
| Moving board | stationary | 0.38° | 0.64° |

All eight separate ramp and stair starts also passed at normal speed. The moving board with the previous standing pose and IMU alone produced 8.22° roll and 10.28° pitch. These tests cover straight approaches on the supplied geometry. Turning, larger steps, steeper slopes, different surfaces and real servo performance remain unverified.

Run these checks after building in Ubuntu.

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
.venv/bin/python tools/test_board.py
.venv/bin/python tools/test_terrain_gait.py
.venv/bin/python tools/test_terrain_gait.py --full
```

### Camera

- **V** switches between course overview and follow. **C** toggles free camera and follow on the course or in pilot.
- In free camera hold Control and drag the left mouse button to orbit, middle to pan or right to zoom. Try two-finger scrolling to zoom with a trackpad.
- Keyboard alternatives in free camera are **U/O** for orbit, **I/K** for tilt, **= / −** for zoom, **F/G** for horizontal pan and **Y/N** for vertical pan.

### Earlier flat-ground gait on the course (baseline)

[Measurements](tools/course-results.csv) from 20 fixed-time PyBullet trials in UTM with the DS3218 model. One trial per start and speed. A crossing means 1.90 m of travel from an independent climb or descent start, or 3.90 m on the bank. The test ends if tilt exceeds 35°, centerline deviation exceeds 40 cm or the base drops below 18 cm world height. Time limits are 30 seconds for walking (45 on the longer bank) and 12 seconds for running. There is no steering assistance beyond the existing IMU controller. Each ramp has a 1.20 m horizontal run. Stair tread depth is 20 cm.

| Obstacle | Walk | Run |
|---|---|---|
| 5° ramp | Both directions crossed | Both crossed with more drift |
| 12° ramp | Uphill timed out, downhill crossed | Uphill left line, downhill crossed with 25° peak tilt |
| 8 mm stairs | Uphill timed out, downhill crossed | Uphill exceeded tilt limit, downhill crossed |
| 20 mm stairs | Uphill timed out, downhill crossed | Both timed out |
| 8° bank | Both directions crossed with 25.5–36.7 cm drift | Both exceeded drift limit |

To repeat geometry and checkpoint checks, then walking and running trials, use a built Ubuntu checkout.

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
.venv/bin/python tools/test_course.py
.venv/bin/python tools/test_course.py --speed .16
.venv/bin/python tools/test_course.py --speed .66
```

## Keyboard driving in UTM

Run `./tools/bori pilot` from the Ubuntu desktop after building. Click the native Bullet Physics window. Hold W/S or Up/Down for forward/reverse, A/D to strafe and Q/E or Left/Right to turn. Release to stop, or press Space. Release the keys before switching windows. A continuous input times out after eight seconds. Release and press again to resume. The camera follows the robot. Use Ctrl+C in the launching terminal to exit.

| Forward keys | Mode | Approximate simulated speed |
|---|---|---|
| Ctrl + W | Slow | 4.1 cm/s |
| W | Walk | 9.7 cm/s |
| Shift + W | Run | 39.7 cm/s |

Up works in place of W. Use Control on the Mac keyboard. Ctrl takes priority if both modifiers are down. Turning, strafing or reversing reduces the run command. Run uses a faster diagonal gait. The table shows measured straight-line speeds on level ground in fixed-step trials. See [speed tests](VALIDATION.md#speed-tests) for limits and repeatability.

### Four-legged sit

Releasing the movement keys stops walking. After 60 seconds of inactivity the walking simulator requests the same four-legged sit as **T**. Movement, emotes and standing back up restart the countdown. The usual stance and contact checks still apply. With the preview enabled, the eyes and sound lead the lowering motion by one second. You can also tap **T** manually after one second at a standstill. Bori stays down with IMU correction active. Tap **T** again to stand. Allow one second for each transition.

In the walking simulator, after half a second on all four feet while seated, lift either front paw for at least 0.25 seconds and put it back down. The other three feet must keep contact. After 0.1 seconds back on all four feet and a level stance check, BORI requests the same stand as **T**. The detector filters brief contact gaps up to 50 ms. Contact loss can also mean uneven ground. This feature is simulation-only. The physical robot still needs a commissioned sit and stand controller.

Run `ROS_DOMAIN_ID=96 .venv/bin/python tools/test_paw_wake.py` in a sourced Ubuntu workspace to test each front switch with synthetic contact loss and a PyBullet stand.

While down, hold **W/S** to crawl forward or backward, **A/D** to move sideways and **Q/E** to turn. The arrow keys also work. Release movement keys or press **Space** to stop in the low pose. The feet lift in diagonal pairs as Bori moves. Shift is capped to a short stride. Release movement keys and tap **T** to stand. The ROS trick service accepts `sit` and `stand`. Stand before asking for other tricks.

![Bori lowering onto four paws and standing again](docs/bori-sit.gif)

### Tricks

Stop driving, wait one second on level ground and tap **H** for a front-left handshake, **B** for a seated beg with both front paws raised, **J** for a small jump or **M** for a six-second dance with side-to-side sways, dips and nods. With the OLED preview enabled, the eyes appear one second before each emote starts and linger for one second after it finishes. The native window and the dashboard both support these keys. Each motion runs to completion and returns to stance. Space stops walking. Wait for the trick to finish before driving again. Overlapping requests and requests without recent four-foot support are rejected.

To command a trick from another terminal while pilot runs, use the following. Replace shake with beg, jump or dance as desired. Use domain 89 for the dashboard or the simulation's own ROS domain for headless launches.

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /bori_sim/trick pavlov_mini_msgs/srv/SetGait "{gait_filename: shake}"
ros2 topic echo /bori_sim/action
```

For a separate simulation with a speed display, install python3-pygame and run `./tools/bori drive`. This uses the same controls, stops on focus loss and exits with Esc. It uses a separate renderer driven by ROS poses and joints. Run one instance per domain. The native view defaults to domain 90 and the speed display to 89.

## See Bori walk

In the project directory run `./tools/bori sim gui:=true`. Use `./tools/bori sim` for a headless simulation. Then in another terminal from the same directory:

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run bori_bringup check_walk.py
```

For manual simulation, choose walk, stream a small forward velocity, interrupt the stream with Ctrl+C and request stop.

```bash
ros2 service call /bori_sim/set_gait pavlov_mini_msgs/srv/SetGait "{gait_filename: walk}"
ros2 topic pub -r 20 /bori_sim/vel_cmd geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
# After Ctrl+C
ros2 service call /bori_sim/set_gait pavlov_mini_msgs/srv/SetGait "{gait_filename: stop}"
```

Optional keyboard input requires python3-pygame. Run `ros2 run pavlov_mini_visualization manual_velocity_control.py --ros-args -p robot_name:=bori_sim`. G selects walk, Space selects stop. W/S, A/D and Q/E request forward/back, sideways and yaw. Validate gamepad axis ranges and neutral on the simulator before considering hardware.

## How the launch works

- `bori_bringup/launch/bori.launch.py` selects exactly one of sim, sensors or hardware. The first uses /bori_sim, the last two use /bori.
- `gait_control_ros2/src/bori_node.cpp` starts in stance and offers stop and walk. It generates a diagonal gait from Twist at 100 Hz with 14 mm lift, a period blending from 0.56 s to 0.23 s at running speed and Pavlov URDF-based IK. Commands expire after 350 ms and decay to stance. The simulation accepts −0.20 to +0.66 m/s longitudinal, ±0.09 m/s lateral and ±0.80 rad/s yaw. Hardware limits remain ±0.06 m/s forward, ±0.03 m/s lateral and ±0.25 rad/s yaw. Actual travel depends on dynamics. The simulated actuator loop adds IMU feedback. Hardware keeps the tilt interlock. Supplying camera_calibration enables the experimental IMU and camera controller. Without it the original open-loop gait remains active.
- `joints_control` carries 12 named positions in radians. The simulator publishes `joints_state`, `ground_truth`, `contact_detection` and `imu_data`. The PWM hardware has no encoder readback. The bridge publishes IMU and contact only.
- [Hardware bring-up](firmware/README.md) covers the Teensy 4.0, SmartElex BNO085, DS3218 Pro 180° PWM and four Hall sensors. The ST3215-HS serial bus servo requires a different driver.
- The earlier controller remains available through `ros2 launch gait_control_ros2 gait_control.launch.py` in the pavlov_mini namespace. Its gait files, sequence services and calibration scripts belong to that separate experimental path. Do not run its calibration tool or a second joint publisher against the Bori bridge. Gazebo is a passive model demo. Navigation, camera, face, and LiDAR are outside the walking test.

## Source and design references

Based on [Bori](https://github.com/nj2eee/Bori-Quadruped-robot-dog/commit/548a852019e1554268000b1d7df8b594b42de339) and Andrés Flores' [Pavlov Mini](https://gitlab.com/anflores/pavlov_mini/-/tree/36d35051bb90fa1935a5e07e084e6ab4c818465a). [Print guide and Blender assembly](hardware/pavlov/3D_printing.md), [original parts](hardware/pavlov/components.md), KiCad projects, legacy eyes sketch and SparkFun library are under hardware/pavlov. The original BOM and boards describe the earlier hardware. Check mounts, belt geometry and power design before fabrication. Original ROS 1 workspace, duplicated video, manufacturing backups and caches are excluded from the ROS build. The body sketch derives from the team's USB-serial version. Retain upstream notices. Some original package licenses remain unspecified.
