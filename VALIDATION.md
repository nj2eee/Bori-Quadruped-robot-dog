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

## Speed tests

On the Ubuntu UTM VM, [460 recorded trials](tools/bori-results.csv) cover 131 period and input combinations, including repeated samples. The fastest mean passing all eight starting phases was **0.27965 m/s** with a 0.29 s cycle and 0.52 forward command. The measured range was 0.2705–0.2951 m/s. An input of 0.55 at that period averaged 0.2864 m/s but failed two phases. A 0.52 input at 0.30 s failed one. These results apply to the tested grid and model only.

The sampler uses the same C++ gait, joint limits, URDF, motor torque and velocity settings as the simulator. It steps the controller at 100 Hz and PyBullet at 240 Hz on a level plane without room walls. Each trial settles for one second, advances for six, then commands zero for two. Distances come from the simulated base. The period column is the high-speed period. At 0.16 or below the period remains 0.56 s. Invalid targets are rejected before physics.

Pass criteria include finite positions, positive forward progress, height at least 12 cm, tilt at most 15 degrees, absolute heading at most 10 degrees, sideways drift at most 10 cm, stopping displacement at most 12 cm and final-second drift at most 2.5 cm. Each foot must change contact at least six times. The selected setting reached 9.99 cm of sideways drift in one phase. Leave room to steer. This short test does not establish endurance or a physical speed limit.

Three separate real-time ROS 2 runs in the simulated room covered 1.635, 1.682 and 1.601 m in six seconds, averaging 0.273 m/s. Each passed the adapted walk check with at least 0.8 m progress, at most 10 cm endpoint sideways drift, contact changes, command expiry and stable stop. The normal regression suite also passed. The keyboard tests cover modifier handling, release, steering limits and Space. The physical controller retains its original limits.

To repeat the selected fixed-step trials from a built checkout with the simulation environment and python3-pygame installed, run the following.

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
.venv/bin/python tools/test_speed_modes.py
.venv/bin/python tools/speed_sweep.py --periods .29 --speeds .08 .16 .52 .53 .54 .55 \
  --phases 0 .125 .25 .375 .5 .625 .75 .875
```
