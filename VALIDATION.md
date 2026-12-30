# BORI | Performance trot for 12 standard DS3218 servos

See [current stress results](stress-results/README.md) and [controller safeguards](MOTION_GUARD.md). The benchmarks below describe the earlier performance preset.

## Speed tests

Ubuntu ARM64 in UTM, ROS 2 Lyrical, PyBullet DIRECT. Shift + W now requests
0.56 in simulation. The straight trot transitions over 300 ms to a 210 ms
period, 58% stance, 170 mm nominal depth and 14 mm lift. The vertical foot
trajectory lags the horizontal phase by 7.5% of a cycle. The 2.5 kg mass,
6 V assumptions, motor limits, IMU loop and hardware limits were unchanged in that benchmark.
The sampler uses numeric periods for legacy tests. Use --performance in
speed_sweep.py to exercise the new compiled preset.

| Across eight starts | Original 6 s | Performance 6 s | Performance 15 s |
|---|---:|---:|---:|
| Forward speed, mean (m/s) | 0.25725 | 0.35514 | 0.36774 |
| Slowest start (m/s) | 0.2376 | 0.3519 | 0.3658 |
| Worst tilt (degrees) | 2.10 | 2.81 | 2.81 |
| Maximum lateral excursion (cm) | 3.77 | 4.17 | 8.45 |
| Maximum explicit braking travel (cm) | 4.00 | 4.56 | 4.48 |
| Positive mechanical work per metre (J/m) | 15.279 | 8.512 | 8.059 |
| Joint torque RMS (N·m) | 0.6515 | 0.5815 | 0.5763 |

The 6 s mean improved 38.1%, with 44.3% less estimated positive work per
metre. Tilt and stopping distance increased. Use the earlier acceptance
criteria below plus a 3° peak tilt ceiling for promotion. Raw CSV PASS
marks the original envelope. The summary tool also applies the 3° gate.
At each 240 Hz step during the forward command we sum positive motor torque
times angular velocity across 12 joints, integrate and divide by net forward
distance. Torque RMS spans all joints and forward steps within each trial.
Values are averaged over starts. These measures exclude idle draw, motor losses,
gearbox friction and the stop. They cannot predict battery life or thermal safety.

[UTM records](tools/trot-results/) include first (4 s) and fine (5 s)
single-start screens. Next, phase, offset and tall use 6 s. Long and long2
use 15 s. Each begins with 1 s stationary and ends with 2 s stopping.
The 0.58 input / 60% stance candidate drifted 10.81 cm in one longer run.
The selected 0.56 input / 58% stance gave more lateral margin than the faster
0.58 input / 58% stance. This is a finite search on a level plane.

All eight [compiled runs](tools/trot-results/compiled.csv) matched the selected
rows in tall.csv. All 16 slow and walk starts passed. Three [real-time ROS runs](tools/trot-results/ros-checks.txt)
averaged 0.359 m/s over nominal six-second commands with stable stops.
Nine keyboard tests, the [actions, push and terrain-assisted board checks](tools/trot-results/regression.txt)
passed. Terrain traversal, prolonged endurance and physical operation were not
tested for the new gait.

### Reproduce the selected comparison

From the project root after building, sourcing install/setup.bash and activating
the PyBullet environment, run in a fresh output directory.

```bash
root=$PWD
cd "$(mktemp -d)"
python3 "$root/tools/tune_trot.py" base.csv
python3 "$root/tools/tune_trot.py" chosen.csv --params .56 .21 .58 .17 .014 .075 0
python3 "$root/tools/tune_trot.py" extended.csv --seconds 15 --params .56 .21 .58 .17 .014 .075 0
python3 "$root/tools/trot_summary.py" base.csv chosen.csv extended.csv
python3 "$root/tools/speed_sweep.py" --performance --speeds .56 --phases 0 .125 .25 .375 .5 .625 .75 .875
```

For real-time checks start a fresh flat simulator with ./tools/bori sim and
run python3 bori_bringup/scripts/check_walk.py --run in a second sourced shell
in the same isolated ROS domain. Use a fresh simulator for each repetition.

## Historical comparison at 8bddc19 before performance tuning

In Ubuntu ARM64 on UTM, PyBullet DIRECT with ROS 2 Lyrical, the fastest qualifying
standard gait averaged **0.25725 m/s**, 35.2% below the PRO. This is the best of
179 settings tested per model on level ground. It is neither a physical limit
nor a sustained endurance result. The [historical PRO baseline](docs/pro-validation.md)
is from bori-ds3218-imu at e60d8cf. Both profiles use the same gait sampler,
URDF, 2.5 kg scaled mass, 6 V, 100 Hz targets, 50 Hz PWM and 240 Hz physics.

| Twelve identical motors | Standard | PRO |
|---|---:|---:|
| Gaits passing all eight phases | 67/179 | 130/179 |
| Individual grid trials | 785 | 1,173 |
| Period / input | 0.23 s / 0.50 | 0.23 s / 0.66 |
| Mean speed (m/s) | 0.25725 | 0.39680 |
| Range (m/s) | 0.2376–0.2645 | 0.3683–0.4113 |
| Worst tilt / absolute yaw | 2.10° / 3.08° | 2.44° / 5.12° |
| Maximum lateral displacement | 3.77 cm | 4.78 cm |
| Maximum explicit braking travel | 4.00 cm | 5.27 cm |

The [grid](tools/pwm-results/pwm-grid.csv) and [refinement](tools/pwm-results/pwm-refine.csv)
stop a setting after its first failed start. Each qualifying setting passed phases
0 through 7/8 in increments of 1/8. Each trial settled for 1 s, advanced for 6 s
and stopped for 2 s. Acceptance requires finite positions, positive travel,
height ≥12 cm, tilt ≤15°, absolute yaw ≤10°, lateral excursion ≤10 cm,
braking ≤12 cm, last-second displacement ≤2.5 cm and at least six contact
transitions per foot. Braking excludes the 350 ms command timeout.

[Replaying the PRO input on standard motors](tools/pwm-results/controls.csv)
passed only 3/8 starts. Slow and walk passed 8/8 each. The previous Shift + W used 0.50 in
simulation only. That comparison preceded the optional pack telemetry firmware.

## IMU stabilization

- [Standing push](tools/pwm-results/push.txt). Apply 1.6 and 0.8 N·m around
  X and Y for 100 ms. Roll/pitch RMS over 3 s fell from 0.0738° to 0.0533°
  on standard and from 0.0741° to 0.0410° on PRO with local feedback enabled.
- [ROS IMU only](tools/pwm-results/rosimu.txt). A 14 s platform motion peaks at
  15° pitch then 12° roll. With local motor feedback disabled and 1,400 simulated
  IMU samples sent to the controller, peak body roll/pitch fell from 12.18°/15.33°
  to 8.28°/10.31° on standard and from 12.17°/15.33° to 8.29°/10.31° on PRO.
  Neither kept the body flat. One real-time run each, subject to scheduling.
- [Terrain-assisted board](tools/pwm-results/board.txt). With local IMU feedback
  and ideal simulated ground-height rays, peak roll/pitch was 0.36°/0.74° on
  standard and 0.38°/0.64° on PRO. This extra geometric information is unavailable
  to the BNO085 alone. These numbers do not measure webcam performance.
- At each model's own preset, disabling local attitude and heading feedback
  reduced passing starts from 8/8 to 7/8 on standard and 3/8 on PRO.
  See the [on/off replay files](tools/pwm-results/). The different speeds make
  this an assessment of each preset, not a direct comparison at equal speed.

## Model and limits

The supplier screenshot rates the standard servo at 20 kgf·cm and 0.17 s/60°
at 6.8 V. We treat these as stall torque and unloaded speed and scale both
torque and angular speed by 6/6.8, giving 17.65 kgf·cm and 0.193 s/60° at 6 V.
These extrapolations need loaded bench measurements. The PRO retains its original
interpolation. Both models assume direct 1:1 drive, a linear torque-speed drop,
3 µs deadband and ideal orientation/gyro. There is no thermal, current sag,
gear lash or sensor noise model. No physical robot was operated.

The original jump reached 0.1725 m and missed the 0.175 m test. Delaying
the simulated tuck by 60 ms yielded 0.1779 m and ten airborne physics ticks.
[Action, push and keyboard regression results](tools/pwm-results/suite.txt).
No physical jump is qualified.

## Reproduce

Build with ./tools/bori build and source install/setup.bash. Activate the
PyBullet environment. Run from the project root, using a separate working
directory for CSVs to preserve the recorded results.

```bash
root=$PWD
python3 tools/test_speed_modes.py
python3 tools/test_actions.py
for m in standard pro; do
  python3 tools/test_imu_level.py --model "$m"
  python3 tools/test_board.py --model "$m"
done
cd "$(mktemp -d)"
python3 "$root/tools/compare_pwm.py"
python3 "$root/tools/compare_pwm.py" --refine
python3 "$root/tools/pwm_summary.py"
phases=(0 .125 .25 .375 .5 .625 .75 .875)
python3 "$root/tools/speed_sweep.py" --periods .23 --speeds .08 .16 .66 --phases "${phases[@]}" > controls.csv
for m in standard pro; do
  x=.50
  if [ "$m" = pro ]; then x=.66; fi
  for mode in on off; do
    opt=()
    if [ "$mode" = off ]; then opt=(--no-balance); fi
    python3 "$root/tools/speed_sweep.py" --model "$m" --periods .23 --speeds "$x" --phases "${phases[@]}" "${opt[@]}" > "$m-$mode.csv"
  done
done
```
