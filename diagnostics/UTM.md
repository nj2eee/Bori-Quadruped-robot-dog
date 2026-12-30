# UTM verification

Ubuntu ARM64 guest, ROS 2 Lyrical, PyBullet DIRECT, standard DS3218 simulation, source base b2251af. Rebuilt bori_controller and bori_sample with CMake Release and used the existing ROS description and interface packages. The Rust release build ran alongside the Python adapter in Ubuntu. No physical robot was connected.

| Six-second sprint | Speed (m/s) | Peak tilt | Lateral (cm) | Records |
|---|---:|---:|---:|---:|
| Baseline without recorder | 0.3310 | 2.36° | 2.34 | — |
| Observer 1 | 0.3011 | 2.81° | 2.01 | 190 |
| Observer 2 | 0.3309 | 2.24° | 1.87 | 191 |
| Observer 3 | 0.3355 | 2.31° | 2.27 | 189 |

All three monitored trials passed the existing check_walk.py sprint, timeout and stable-stop assertions. Mean speed was 0.3225 m/s. The first pass was close to the 0.30 m/s threshold. One baseline cannot establish a performance penalty. Counts include setup, camera verification, movement and telemetry loss.

Each verify.py run checked synthetic JPEG detection, preview expiry, frame exclusion from recorded JSON, commanded positions, simulated effort, contacts, speed and IMU loss after stopping PyBullet. Stopping the simulator produced an imu_stop guard state and missing IMU alert. A teardown race during development was addressed by finishing ROS callbacks before shutdown. The final three runs had no traceback.

Rust unit checks covered stale data, tilt, guard alerts, bounded files and restart. Firefox rendered the dashboard in Ubuntu. The screenshot is from an idle simulation. Temperature, real pack telemetry, physical emergency stop, external camera and real servo behavior remain unverified. No change was made to motor commands or protection thresholds.

![Dashboard from UTM](dashboard.png)

## Forward keys and simulated ball tracking

In an isolated X11 session in UTM, the [keyboard trial](results/continuous-keys.txt) held W and Shift+W for 12 seconds each. Both continued past eight seconds. The test checked the controller output and forward displacement once per second, then verified zero output after release, Space and focus loss. A separate run with concurrent simulations saw idle output on the first sample after switching to run. The controller still stops on stale sensor data.

The [PyBullet trials](results/ball-tracking.txt) used tools/check_ball.py with a simulated RGB camera. Both approaches stopped with a 0.228 m gap. The flat demo now renders just the floor and ball in a separate physics client. Only the RGB pixels reach the tracker. The GUI preview runs in a child process so opening its window cannot block sensor updates. This test excludes obstacles, camera hardware and physical stopping distances.
