# ST3215-HS simulation report

Ubuntu ARM64 in UTM, ROS 2 Lyrical and PyBullet 3.2.7 in DIRECT mode. Workspace on the guest is `~/Bori-ST3215-HS`. The [actuator model](../../pavlov_mini_pybullet/scripts/st3215_hs.py) uses [Waveshare's HS endpoints](https://docs.waveshare.com/ST3215-HS_Servo_Motor) at 12 V, 106 rpm unloaded and 20 kgf·cm stalled. Linear torque derating, gains, rigid contacts and a uniformly scaled 2.5 kg Pavlov body approximate the mechanism. Bus latency, heating, supply sag, backlash and the actual distribution of mass have not been measured.

## Straight-line speed

| Keys | Input | Mean speed in simulated time | Range in m/s |
|---|---|---|---|
| Ctrl+W | 0.08 | 0.0425 m/s | 0.0422–0.0429 |
| W | 0.16 | 0.1024 m/s | 0.1014–0.1030 |
| Shift+W | 0.65 | 0.4705 m/s | 0.4594–0.4803 |

The inputs set gait parameters. Actual velocity comes from displacement. Files speed.* and fine.* record 44 exploratory and 200 refinement trials at six seconds. Files long.* contain 60 candidate combinations at eight equally spaced initial phases, 12 seconds each. The highest mean among candidates passing every phase used a 245 ms run period and 0.65 input. This is a sampled optimum on a flat plane. The exploratory sampler came from the prior workspace with matching sampler sources. [Final preset trials](presets.csv) used the rebuilt workspace and reproduced the winning speeds.

[Trial code](../../tools/speed_sweep.py) allows one second to settle and two seconds to stop. Every pass requires finite values, positive progress, base height ≥120 mm, tilt ≤15°, yaw ≤10°, lateral deviation ≤100 mm, braking excursion ≤120 mm, final second drift ≤25 mm and at least 12 contact transitions per paw in the long runs. The winning set peaked at 2.71° tilt, 45.8 mm lateral drift and 53 mm braking excursion.

[Live ROS run 1](wall1.log), [run 2](wall2.log) and [run 3](wall3.log) measured 0.3916, 0.4115 and 0.4258 m/s over six wall-clock seconds each. Mean 0.4096 m/s. VM scheduling affects this result. Physical commands remain limited to 0.06 m/s forward magnitude for commissioning.

## Balance and recovery

* [IMU test](test_imu_level.log) used 1,400 simulated samples on a moving support. Feedback reduced peak absolute roll from 12.17° to 8.21° and pitch from 15.33° to 10.20°. The torso still tilts. The separate [terrain-aware experiment](board.log) uses simulated surface information unavailable from the IMU alone.
* [Recovery](test_recovery.log) finished upright from 15 roll poses and six signed 100 ms disturbances at 6, 7 and 8 N·m. The [initial trial](recovery.log) failed at −7 N·m. After [tuning](tune/) the first rocking interval, the same cases passed. Peak tilt reached 178.7°. This measures recovery as well as bracing. It cannot establish a general success rate. Self-collision, leg clearances and contact with obstacles remain unverified. Physical recovery is disabled.
* [Tests](test.log), [verification](verify.log), [twist](twist.log) and [exit codes](exit.log) cover protocol loopback, keyboard, locomotion, stopping and emotes. The physical mic, OLEDs, camera, servos, IMU and power electronics were outside this run.

## Repeat after the root quick start

Use a clean Ubuntu shell in the repository. Keep other simulation sessions stopped.

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./tools/bori test
./tools/bori verify
.venv/bin/python tools/test_imu_level.py
.venv/bin/python tools/test_recovery.py
.venv/bin/python tools/test_st_run.py
.venv/bin/python tools/speed_sweep.py --periods .245 --speeds .08 .16 .65 --seconds 12 --phases 0 .125 .25 .375 .5 .625 .75 .875
python3 tools/summarize_st.py
```

The final command ranks the archived CSVs. Use [S1 review notes](../../hardware/st3215_hs/README.md) before any hardware work.
