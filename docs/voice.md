# BORI voice and OLED playback

Install python3-pygame on the Ubuntu machine or Pi, then run `./tools/bori build --packages-select bori_bringup`. The ROS voice process uses the system Python and the default SDL audio device. It never changes system volume or sends motor commands. A missing playback device leaves the other nodes running.

## Interactive use

```sh
./tools/bori pilot
# Or start quietly
BORI_VOLUME=0.2 ./tools/bori course
# Or disable the voice process
BORI_AUDIO=false ./tools/bori pilot
```

Pilot and course enable audio by default. In a second sourced terminal on the pilot machine, adjust only BORI's mixer gain with the commands below. The range is 0.0 (mute) to 1.0. The default is 0.45. Course uses domain 91 by default.

```sh
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 param set /bori_sim/voice volume 0.0
ros2 param set /bori_sim/voice volume 0.45
ros2 topic echo /bori_sim/audio_event
```

## Timing

| Trigger | Sound |
|---|---|
| Startup or waking from sleep | Wake on entry to idle |
| T | Rest or wake at the start of the one-second sit or stand preview |
| H | Front-left paw clears the ground while the other three support BORI, from 0.85 s into the action |
| B | 0.268 s into preparation, about 0.73 s before motion (2 s earlier than the previous measured lift) |
| J | Rising cue when all paws leave the floor, landing cue on first renewed foot contact |
| M | Six seconds of dance audio starting one second before motion, ending one second before the dance finishes |
| Walking, running or turning | Short chirp on entry, with separate left and right sweeps |
| Rest glance | Random coo, peep or trill, with a 14–30 s cooldown and no immediate repeats |
| Sleep | One murmur at five minutes, then quiet |
| Slope, stairs or bank | Worried chirp on entry |
| X eyes or contact fault | Lift or fault alert |

The voice node observes expression, action and contact_detection in the same namespace as the face. The eyes keep their one-second lead and hold. Earlier cues require a prepare message. Without a preview they fall back to the start of the action. The jump file is split at load time, so landing follows measured airtime. If the expected paw transitions never occur, the contact cues stay silent. Dance uses the supplied 2668-Danceaudio-intro.mp3 converted to two three-second passes in a single 48 kHz mono PCM file. The other cues are synthesized effects. Both channels carry the same sound. Playback follows wall time so a slow simulator can finish its motion later than the clip. A transition can interrupt a previous cue. Contact warnings take priority and stale expression data stops playback. A seated beg may briefly show X eyes and trigger the lift cue when all four feet clear the floor.

## Watching at rest

The existing calibrated HP observer compares successive small grayscale frames. It reports left or right movement on scene_motion and ignores broad lighting changes. It does not identify people or store images. During rest, movement can attract the gaze after three quiet seconds. Without input the first glance comes after 12–16 s, with 6–14 s between glances. Glances last 1.2–2.2 s. The resting eyes switch from hearts to a single dash each 10 seconds after the sit action starts, excluding its preview. This visual change is silent. The eyes and sounds are independent of joint commands. Resting glances leave the body still in PyBullet and on hardware.

The face reads terrain classifications from the existing camera pipeline. In course mode, a simulation-only estimate uses the deck layout up to 60 cm ahead. This tests the reaction independently of camera accuracy. During sleep the Pi and body stay powered, and lift and fault warnings remain available.

## Raspberry Pi

Select and test the configured MAX98357A I²S output in Linux first. For a sensor-only check with servo power isolated, supply the actual separate USB paths for the Teensy and Black Pill.

```sh
./tools/bori sensors port:=/dev/serial/by-id/TEENSY face_port:=/dev/serial/by-id/BLACK_PILL audio:=true volume:=0.15
```

Hardware mode also accepts audio and volume. Follow [commissioning](../firmware/README.md) first. The Pi uses /bori/voice. The face node can run without a screen when audio is enabled. The physical controller still needs to supply the corresponding actions to trigger tricks. The STM32 firmware does not play audio.

## Verification

With pilot running and the second terminal sourced as above, leave BORI standing and release the keys. Run `python3 tools/check_face.py --audio` to exercise the simulated body and display and verify one audio event per cue, including separate takeoff and landing. The test checks early cues against action starts with 180 ms tolerance. Run `python3 tools/check_rest.py` in a fresh stationary pilot session to check a simulated glance and injected terrain events. Use `python3 tools/test_scene_motion.py` for synthetic camera frames. It does not measure speaker latency.

To audition the fixed cues without a robot, run `ros2 run bori_bringup voice.py --ros-args -r __ns:=/voice_test` and `python3 tools/check_voice.py` in separate sourced terminals on the same ROS domain. The test sends only simulated expression, action and foot-contact messages. Run `python3 -m unittest discover -s bori_bringup/test -p test_voice.py` to check assets and cue selection without playback.
