# BORI flight recorder

A Rust service serves the dashboard on loopback, calculates command mode, peak and RMS joint torque, flags missing inputs and high tilt, and writes rotating newline-delimited JSON. A Python adapter uses the existing ROS 2 messages and subscribes without publishing motion commands. The controller runs independently of the monitor.

## Run in Ubuntu

Use the same ROS domain and sourced workspace as BORI. The example assumes a built workspace at the repository root and an active Python environment with rclpy and the workspace messages. Install stable Rust with Cargo and the Linux flock utility if missing. No extra Rust ROS bindings are needed.

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
cargo build --locked --release --manifest-path diagnostics/Cargo.toml
./diagnostics/run.sh
```

Open [the dashboard](http://127.0.0.1:8787) in Ubuntu. Run the simulator as usual in a separate terminal, or start the observer first to capture startup events. Use Ctrl+C to finish. For a remote browser, forward the port over an existing trusted SSH connection, for example `ssh -N -L 8787:127.0.0.1:8787 bori-pi` when running on the Pi. The server has no authentication. Keep it on loopback.

- Use `./diagnostics/run.sh --namespace bori` to observe a running hardware namespace. The default is `bori_sim`. No USB or serial device is opened.
- Optional camera input requires OpenCV, NumPy and an existing trusted ROS CompressedImage publisher. Pass `--camera-topic /camera/image/compressed` using the actual topic name. A yellow region is highlighted using BORI's detector. Only the detection flag enters the log. The preview does not steer BORI. The native PyBullet camera and HP USB webcam do not automatically publish this topic.
- Set BORI_PYTHON for the adapter interpreter, BORI_PORT for the loopback port or BORI_LOG_DIR for a dedicated writable directory. The defaults are python3, 8787 and ~/.local/state/bori/8787. Rebuild after code or HTML changes.

## Interpreting the data

The dashboard polls GET /api/state five times per second. A missing source clears its values after 0.5 s (1 s for slower inputs), and an adapter stall hides all measurements after 1 s. These thresholds are for display only. BORI's existing motion controller owns protection and braking.

| Signal | Meaning |
|---|---|
| joints_control | Commanded joint angles in degrees, ordered FL, FR, BL, BR and hip roll, hip pitch, knee within each leg |
| joints_state | PyBullet joint efforts in N·m. RMS across 12 joints is a load indicator at the sample instant. Physical DS3218 torque and temperature are unavailable. |
| ground_truth | Simulated horizontal displacement per wall-clock second over roughly 200 ms |
| vel_cmd, guarded_vel | Requested and allowed forward, lateral and yaw commands. Mode describes allowed commands. |
| imu_data, contact_detection | Roll, pitch, yaw and foot contacts. A tilt above 30° on either axis raises a diagnostic warning. |
| motion_guard, action, expression, terrain | Controller status, action, eye expression and terrain label when published |
| pack, armed, estop | Optional BatteryState in V and A and Bool topics. The current bridge uses negative current for discharge. An absent E-stop signal gives no information about the physical switch. |
| Host | CPU and memory usage from Linux /proc and thermal zone 0 where available. A VM reports guest metrics. |

## Logs and verification

Each line in flight.ndjson is a schema-1 snapshot, nominally 10 Hz plus observed guard, action, armed and E-stop changes. Fields include sample_ms and received_ms in Unix milliseconds, alerts, invalid-message count and available measurements. The file syncs on transitions and about once a second. The recorder rotates at 8 MiB and on restart, retaining seven prior files, newest first, from flight.1.ndjson to flight.7.ndjson. A single writer holds a lock. A disk write error stays visible until restart. Copy logs before they roll over. A sudden power loss may truncate the last record. Sampled logs can miss brief peaks and ROS best-effort messages.

```bash
tail -n 1 ~/.local/state/bori/8787/flight.ndjson | python3 -m json.tool
cargo test --locked --manifest-path diagnostics/Cargo.toml
python3 diagnostics/verify.py
```

The last command starts PyBullet DIRECT, sends commands only to the simulated controller, tests synthetic camera input and stops the simulator to check loss of telemetry. Use an unused local ROS domain (default 93) and free port (default 18787). Override with BORI_TEST_DOMAIN, BORI_TEST_PORT or BORI_CONTROLLER for a custom controller binary. Run the release build first and use a Python environment with PyBullet, OpenCV and ROS. Test logs are temporary.

See [UTM test results](UTM.md).
