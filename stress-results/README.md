# Standard DS3218 stress retest

**Keep the physical speed cap at 0.06 m/s.** Straight walking and twist heading improved, but simulated joints still reach the estimated torque ceiling. The timed cooldown is a workload precaution. The tests establish neither winding temperature nor electrical safety.

Ubuntu ARM64 in UTM, ROS 2 Lyrical, PyBullet DIRECT, 12 standard DS3218s, 2.5 kg, 6 V. Compared with [the previous controller](https://github.com/nj2eee/Bori-Quadruped-robot-dog/commit/b447c004787da2ce7bab49ed0b5fc0b7d13a7731). No hardware was added, connected or flashed for these tests.

## Endurance results

| Metric | Baseline | Revised |
|---|---:|---:|
| 30 min walk, forward travel | 188.21 m | 202.96 m |
| Walk, maximum lateral deviation | 3.227 m | 0.086 m |
| Walk, peak tilt | 3.21° | 2.68° |
| 100 walk/run pairs, forward travel | 90.17 m | 84.70 m |
| Walk/run, maximum lateral deviation | 0.866 m | 0.094 m |
| Walk/run, peak tilt | 3.08° | 2.72° |
| Sit/stand height checks | 100/100 | 100/100 |
| Sit/stand, signed fore-aft displacement | −1.109 m | +0.012 m |
| Twist endpoints beyond 3° in the requested direction | 103/200 | 200/200 |
| Twist, peak absolute yaw | 34.86° | 3.94° |
| Twist, maximum lateral deviation | 49.6 mm | 7.0 mm |
| Twist, signed fore-aft displacement | −0.275 m | −0.315 m |

Each trial remained upright. The 30 min are accelerated physics time, using the compiled sampler and a long flat floor. The 400 s transitions alternate two seconds of walking with two seconds of running. Pose tests use 100 three-second sit/stand cycles and 100 four-second left/right pairs. They use the simulator's joint trajectories directly. These tests intentionally exclude the ROS duty timer. The short paired-stick test retained all four contacts with 4.52 mm peak foot displacement. Extended twist still creeps backward about 3.15 mm per pair. IMU heading feedback alone cannot measure absolute floor position.

- [Baseline measurements](baseline.csv) and [revised measurements](endurance.csv). Travel is signed X displacement and drift is maximum absolute Y. Brake is the distance between the last active sample and the settled pose. Completed counts only sit or twist endpoints. Angles use degrees unless marked otherwise.
- [Terrain results](terrain.csv). All ten standalone terrain gait runs crossed at input 0.14. Lanes 1–5 are 5° ramp, 12° ramp, 8 mm stairs, 20 mm stairs and 8° bank. Lanes 6–10 test the opposite directions. Maximum tilt was 7.97°. Worst bank drift increased from 22.9 to 25.8 cm. The real camera-assisted profile still stops for stairs and slopes over 8°.

## Torque and speed tradeoffs

The simulated PWM law, torque curve, gravity and slip model stayed in place. The revised gait smooths straight walking targets, limits initial stride demand and ramps the ceiling from 0.52 to 0.56 over one second after the first half second of a sustained fast request. IMU integral trim corrects heading. The physical profile separately limits straight-line yaw correction to ±0.04 rad/s. The paired-stick experiment keeps a bounded yaw trim through reversals. Sit and stand use a small diagonal load transfer only while changing height.

[Matched 120 s trials](torque-comparison.csv) counted samples at or above 99.9% of the modeled stall torque across all twelve joints. Walking saturation fell from 1.080% to 0.712%, and alternating gait saturation fell from 1.884% to 1.781%. Transition peak joint rate fell from 6.33 to 5.84 rad/s. Impact-driven motion can exceed the estimated 5.44 rad/s no-load drive rate. The 1.73 N·m peak persisted. Transition RMS torque rose from 0.568 to 0.578 N·m and the longest continuous interval with at least one joint saturated rose from 58 to 100 ms. This interval may span different joints. The revised sit/stand peak rose from 1.04 to 1.68 N·m. There is no demonstrated physical torque margin.

## Live ROS checks

- Three six-second sprints averaged 0.324 m/s (0.3318, 0.3186, 0.3204) with stable stops and peak tilt up to 2.61°. The previous three-run average was 0.344 m/s. Earlier tuning trials missed the 0.30 m/s acceptance threshold under CPU load. The final simulator can catch up to three fixed steps per callback and drops long delays instead of replaying a backlog.
- On the moving support, peak roll improved from 12.18° to 8.27° and pitch from 15.33° to 10.29° with ROS leveling enabled. Disturbance rejection passed. No rollover recovery was demonstrated.
- The hardware-profile simulation passed injected voltage, current, telemetry loss and manual restart checks. The serial loopback disarmed on stale or invalid commands. Camera replay stopped on hazards or stale IMU data.
- All 32 bringup tests, 11 keyboard/guard/timer tests, five ball tracker tests and the action sequence suite passed. Voice and expression tests were software only. The separate wide Pavlov look replay passed sequence and cancellation but failed its strict foot check (9.36 mm drift, minimum two contacts). That experiment remains simulation only.
- Yellow ball tracking now renders 160 × 120 frames, skips unused spectator images and cancels on a guard stop. No automatic rearming. In overlapping VM runs, tracking cancelled during approach and a separate duty run stopped on an IMU fault at 67.3 seconds. The timing coincided with concurrent load. The cause was not conclusively isolated. The 100 ms IMU watchdog remains enabled.
- The isolated retest passed ball search, approach, stopping, reacquisition, Space override and L toggle. Stopping gaps were 22.6 cm and 22.9 cm. The sequential live duty test limited speed at 40.0 s, entered cooldown at 100.0 s and refused immediate restart.

## Reproduction

Use a built and sourced ROS 2 Lyrical workspace with the PyBullet Python environment activated. The UTM workspace used a rebuilt controller and sampler with existing ROS dependencies. Use `--sampler build-perf/bori_sample` for a standalone CMake build. The mechanical scenarios can be run independently.

```bash
python3 tools/stress_performance.py walk transition sit twist
python3 tools/test_twist.py
python3 tools/test_terrain_gait.py --speed 0.14
python3 tools/test_actions.py
python3 tools/test_imu_level.py
python3 tools/test_ball_tracker.py
python3 tools/test_speed_modes.py
python3 -m unittest discover -s bori_bringup/test
python3 bori_bringup/test/serial_loopback.py
PYTHONPATH="$PWD/bori_bringup/scripts:$PYTHONPATH" python3 bori_bringup/test/vision_loopback.py
python3 tools/check_ball.py
```

For the ROS timing tests set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and the same unused ROS domain in both shells. Start one `./tools/bori sim` in one shell. In the other, run `python3 bori_bringup/scripts/check_walk.py --run` or `python3 tools/stress_cooldown.py` against a fresh flat simulator. The latter commands continuous simulated running for 104 seconds. Restart the simulator between tests. See [the guard guide](../MOTION_GUARD.md) for the separate hardware-profile simulation and C++ checks.

[Selected output](checks.txt) includes the interrupted trials. [Terrain measurements](terrain.csv) and [endurance measurements](endurance.csv) are simulation results, not hardware certification.
