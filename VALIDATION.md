# Bori validation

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

The test covers open-loop forward walking on a simulated level surface. Turning, slopes, disturbance recovery, GUI rendering and physical walking remain unverified. The virtual serial peer cannot test electrical timing, power, mechanical fit, load capacity, sensor mounting or the independent cutoff. Follow the [bench procedure](firmware/README.md) before any powered trial. Calibration is intentionally incomplete until the physical joints can be measured.
