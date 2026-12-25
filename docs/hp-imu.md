# HP Webcam 1300 and BNO085

This experimental path uses only RGB images and BNO085 orientation and gyro measurements for control. It needs no simulated ground heights, depth buffer, foot sensors or encoder data. Existing bridge and firmware interlocks still apply, including receipt of the CONTACT telemetry packet. Its bit values are unused by this controller.

**Keep the robot supported and the servo supply disconnected for initial checks.** The vision detector is a heuristic for supervised straight test lanes. It cannot establish that a path is safe, detect every ledge or infer reliable stair heights. Never rely on it near drops. It does not climb stairs autonomously.

## Calibrate on the mounted robot

1. Fix the HP Webcam 1300 (A5F65AA, DO-B613) rigidly near the face display, pointing forward and slightly down. Align it with the body without yaw or roll. A moving head needs its own pose measurement. Keep the ground visible and avoid the display or paws obscuring the image. Align the BNO085 with X forward, Y left and Z up.
2. In Linux, find the video capture node with `ls -l /dev/v4l/by-id/`. Use the index0 path for this camera. Install python3-opencv and python3-numpy. Use the desktop session. Stop other apps using this webcam.
3. On the Pi, from the repository root, run the following with the actual device path. The path below was observed in Ubuntu under UTM.

```bash
CAM=/dev/v4l/by-id/usb-Chicony_Corporation_HP_Webcam_1300-video-index0
python3 tools/calibrate_hp.py --camera "$CAM"
```

4. Use a flat checkerboard with **9 × 6 inner corners** (10 × 7 squares). Press Space for each of at least 15 sharp views at different angles, distances and positions including the corners of the image. For the final reference, level Bori's torso, hold the board vertical with the long edge horizontal, then press lowercase **v**. The tool fits the lens and downward angle, rejects high reprojection error and writes hp.local.json without overwriting an existing file. The optional --small flag requests 320 × 240. Keep the same focus, crop and resolution afterward.
5. Check the saved resolution, reprojection error in pixels and angle against a physical measurement. Repeat if they disagree. Set verified to true in that local JSON only after these checks. Keep camera calibration separate from joint calibration. Recalibrate if the camera moves.

## Disarmed checks

Follow [firmware setup](../firmware/README.md) and build the ROS workspace. The bridge gets BNO085 data from the Teensy. There is no assumed direct Pi I²C connection. To run the observer with servos disabled, use

```bash
./tools/bori sensors camera:="$CAM" camera_calibration:="$PWD/hp.local.json"
```

In a second terminal at the repository root use

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic hz /bori/imu_data
# Stop the rate display with Ctrl+C
ros2 topic echo /bori/terrain
```

The terrain message carries kind and grade_deg. A grade of zero for stairs or unknown is a placeholder. Try a level lane with two long straight parallel borders, a measured gentle ramp with the same markings, repeated step edges, a single edge and a covered lens. Verify changes with the robot stationary. The observer uses USB receipt times and pairs images to the closest received IMU sample within 50 ms. This cannot compensate for camera pipeline lag. Check for motion blur, frame stalls, vibration and exposure changes on the Pi.

## Behavior and limits

- The observer undistorts the image, rotates rays into a gravity-aligned view and estimates grade from converging side edges. Three separated transverse lines can indicate stairs in either direction. Stripes can trigger false alarms. Unmarked ground, bends, oblique approaches, shadows and hidden descending steps can mislead it. A level classification does not rule out obstacles.
- To opt into assisted hardware mode, add the same camera and camera_calibration arguments to the existing hardware launch with measured joint calibration. The bridge starts disarmed. Without camera_calibration the original controller runs without vision protection. Verify the physical tilt response on a supported fixture before any walking. Check that high-side legs shorten. No startup command enables servos.
- The controller adjusts each foot vertically before inverse kinematics at 100 Hz, limited to 8 mm and 40 mm/s. It uses IMU feedback even while stationary with no clear view. No integral correction is applied. This reduces tilt but leaves residual error.
- A fresh walk request and streamed forward velocity are required. Three matching frames permit a forward command capped at 0.04 m/s on estimated level ground or 0.02 m/s on a 3–8° grade. No reverse, lateral or yaw commands are applied in this mode. These are command limits, not guaranteed speeds.
- Stairs, unknown views, grades above 8°, excessive tilt or lost streams cancel walking and decay the gait toward stance. A new walk request is required. The controller checks IMU and view age on arrival and expires them 100 and 200 ms after receipt respectively. This is not an emergency brake. The bridge has independent disarm checks.

## Reproduce software checks

After building and sourcing the workspace in Ubuntu, run

```bash
python3 bori_bringup/test/test_terrain_view.py
python3 bori_bringup/test/vision_loopback.py
.venv/bin/python tools/test_imu_level.py
./tools/bori test
```

The ROS loopback uses projected test images and synthetic IMU messages with an isolated controller, no hardware bridge. The board test feeds only simulated IMU measurements into the installed controller. In one UTM trial on the 12° roll and 15° pitch board, peak roll fell from 12.17° to 8.23° and peak pitch from 15.33° to 10.33°. Timing can vary. The HP webcam enumerated as 03f0:e107 in UTM and returned frames, but USB forwarding produced corrupt frames and disconnects. Real terrain accuracy, camera latency, BNO085 alignment, and actuator response remain unverified.
