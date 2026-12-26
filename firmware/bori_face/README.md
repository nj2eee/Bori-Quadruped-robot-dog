# BORI dual OLED face

Target hardware is an STM32F401CCU6 Black Pill with the PlatformIO blackpill_f401cc clock and USB configuration. The firmware assumes two **128 × 64 SSD1306 I²C** modules. Confirm the display controller, resolution, header order, supply voltage and board oscillator before flashing or wiring. The Robu listing alone does not establish those details. No physical displays have been tested.

| Black Pill | Left OLED | Right OLED |
|---|---|---|
| PB6 / PB7 | SCL / SDA | |
| PB10 / PB3 | | SCL / SDA |
| GND | GND | GND |

Use the module's rated supply and 3.3 V I²C pull-ups on each bus. Check onboard pull-ups before attaching the modules. Leave PB3 available for I²C2, with SWO disabled. Each bus probes 0x3C then 0x3D, so matching addresses work. Missing panels are retried every two seconds. References include the [ST pin tables](https://www.st.com/resource/en/datasheet/stm32f401cc.pdf) and [PlatformIO board definition](https://docs.platformio.org/en/latest/boards/ststm32/blackpill_f401cc.html).

## Build and bench check

Run from the repository root with PlatformIO Core installed.

```sh
pio run -d firmware/bori_face
```

The binary is in `firmware/bori_face/.pio/build/blackpill_f401cc/firmware.bin`. Programming replaces the Black Pill's existing application. Back it up first. With motor power isolated, verify the target and use an ST-Link over SWD with `pio run -d firmware/bori_face -t upload`. Leave the Teensy firmware intact.

Connect the Black Pill's USB data port to the Pi. Identify both devices with `ls -l /dev/serial/by-id/`. After building the ROS workspace, use separate stable device paths in a sensors-only session. Replace both example paths.

```sh
./tools/bori sensors port:=/dev/serial/by-id/TEENSY face_port:=/dev/serial/by-id/BLACK_PILL
```

The same optional face_port works in hardware mode after [body commissioning](../README.md). Without face_port there is no display serial connection. The face node sends `FACE?` and expects `BORI_FACE,1,3C,3C` with the actual hexadecimal addresses, or 0 for a missing screen. It then sends newline-terminated `FACE,rest` and similar names at 20 Hz over USB CDC. The board displays exclamation marks after one second without a valid command. The node retries a failed connection. The face link has no motor commands.

## Automatic triggers

The face node observes contact_detection, vel_cmd and action under /bori_sim or /bori and publishes expression. The hardware bridge provides contacts. Motion expressions reflect commands, not measured travel. Four foot sensors cannot distinguish being picked up from resting on the chassis.

- Missing or invalid contacts show ! after 300 ms on hardware or 800 ms in simulation. A malformed array or explicit fault triggers immediately.
- Four clear feet for at least 500 ms of continuous readings show X until any contact returns. This overrides heart eyes and can occur briefly during the simulated seated beg.
- Action messages repeat while active and expire after 500 ms. Shake shows one `^` on each OLED, beg has large pupils, jump shows one centered `-` on each OLED and dance uses stars. With face_preview enabled, PyBullet announces prepare:shake, prepare:jump, prepare:beg, prepare:dance prepare:sit or prepare:stand for one second before starting the pose. The eyes stay on for one second after the action returns to idle. Hearts last through standing up. New actions, movement and contact warnings take priority. Live driving commands have no lead time. An explicit stop holds the last motion expression for one second.
- Turns shift gaze, walking smiles and running narrows the eyes. Motion expires after 350 ms. A moving crouch displays motion.
- A stationary sit shows hearts for 10 seconds, then a dash per eye between brief glances. ROS publishes rest_dash and the display driver reuses the existing jump graphic without triggering a jump sound or motion. Rest and idle enter sleep after 300 seconds of inactivity. A new motion or action wakes the face. Camera motion and the glances themselves do not reset the timer.
- Uphill, downhill, stairs and simulated banks show worried eyes for one second after the last detection while awake. Lift and contact faults have priority. Reflash the face board to recognize worried, look_left and look_right.

PyBullet supplies action automatically. The physical body has no sit or trick controller yet. For integration, publish the actual action name on /bori/action at 10 Hz while active. To test hearts independently in a second sourced terminal, use the display-only service below. Send false to clear. This never moves the legs.

```sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /bori/face_rest std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /bori/expression
```

## Simulation and regression tests

Build bori_bringup again after changing the shared C++ renderer. Run `./tools/bori pilot` on Ubuntu. Click the Bullet window for keyboard input. Escape in the preview hides the display. Set BORI_FACE_PREVIEW=false to start without it.

In a second terminal on the same Ubuntu machine, with BORI standing idle, run the following. Leave the controls untouched during the automated demonstration. The lift test uses a separate DIRECT world and a virtual USB device.

```sh
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=90
python3 tools/check_face.py
.venv/bin/python tools/test_face_lift.py
python3 -m unittest discover -s bori_bringup/test -p test_face.py
```
