# BORI knee PRO gait in UTM

All four knees use DS3218 PROs. Hip1 and hip2 remain standard DS3218s. The simulator and offline sampler blend toward 175 mm depth and a 10 mm forward foot offset during fast forward motion. The old targets were 170 mm and zero offset. The period remains 210 ms. The normal walk and physical controller retain their existing targets.

## Front hip2 load during 100 walk/run pairs

| Metric | Previous knee gait | Tuned knee gait |
|---|---:|---:|
| Left saturation | 6.18% | 4.25% |
| Right saturation | 4.84% | 4.04% |
| Left RMS torque | 0.739 N·m | 0.694 N·m |
| Right RMS torque | 0.653 N·m | 0.622 N·m |
| All-joint saturation | 1.261% | 1.072% |
| Longest continuous interval with any joint saturated | 100 ms | 41.7 ms |
| Peak heading error | 4.92° | 3.21° |
| Travel | 85.57 m | 82.68 m |
| Maximum lateral drift | 9.79 cm | 11.76 cm |
| Final stopping displacement | 2.30 cm | 3.70 cm |

Saturation counts active samples at or above 99.9% of each joint’s modeled stall torque magnitude. RMS torque includes all active samples. The [control](hybrid-results/before-transition.json) used the earlier knee configuration. The [tuned run](hybrid-results/final-transition.log) used a fresh build with the selected constants. Each cycle alternated two seconds at 0.16 input and two at 0.56. The 400 s endurance test records drift over the full route, separately from the 10 cm limit for short speed trials.

Short trials explored front command smoothing, stride scaling, period, depth and offset. [Longer trials](hybrid-results/candidates.csv) narrowed the choice. At 10 mm both front hips had lower RMS torque and saturation than at 8 mm, with about 3 mm more drift. At 14 mm drift rose to 18.8 cm. This selection favors reduced front loading while retaining straight tracking and speed. The same deterministic conditions informed tuning and verification.

## Checks and limitations

The [eight fast starts](hybrid-results/final-fast.csv) all passed. Mean speed fell from [0.3481](hybrid-results/before-fast.csv) to 0.3352 m/s. Worst braking excursion rose from 4.72 to 6.00 cm. The [walk](hybrid-results/final-walk.log) ran for 1,800 simulated seconds. The [sit test](hybrid-results/final-sit.log) checks 100 cycles and the [twist test](hybrid-results/final-twist.log) checks 200 endpoints. The [action suite](hybrid-results/final-actions.log) includes disturbance rejection. With PRO knees the original simulated dance missed its lateral travel check. Increasing its sway coefficient from 0.13 to 0.14 restored the required motion without changing the checks.

PyBullet DIRECT used a 2.5 kg robot, estimated 6 V torque and speed curves, a 240 Hz physics clock and 50 Hz commands on level ground. These tests exclude live ROS timing, battery sag, winding temperatures and physical contact clearances. Keep the physical 0.06 m/s command limit, calibration requirements and independent cutoff. No hardware was driven.

## Reproduce

Build and source the [ROS workspace](../README.md) and activate the PyBullet virtual environment. The UTM trials used separate fixed-step processes with the same compiled sampler. Both CLI tools also accept --sampler with a path to a standalone build.

```bash
python tools/stress_performance.py walk transition sit twist
python tools/speed_sweep.py --performance --speeds .56 --seconds 12 --phases 0 .125 .25 .375 .5 .625 .75 .875
python tools/test_actions.py
python tools/test_ds3218_models.py
python tools/test_speed_modes.py
```

The ROS parameters servo_model and pro_joint default to hybrid and knee. The CLI equivalents are --model and --pro-joint. Changing motor placement retains the tuned gait. Use revision 8d0d2c4 with explicit hybrid and knee options to reproduce the previous gait.
