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
