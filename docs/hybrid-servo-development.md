# BORI DS3218 hybrid actuator development

## Starting point

This branch starts from the DS3218 performance work. That branch reports a 0.324 m/s simulated performance trot and residual modeled torque saturation during longer gait and transition tests. Its separate DS3218 PRO simulation reports 0.3968 m/s in a finite level-ground sweep. Both use a 2.5 kg simulated body and estimated 6 V servo behavior. Neither result measures a physical robot or proves a safe continuous torque rating.

The hybrid target is **eight standard DS3218 servos and four DS3218 PRO servos**. The initial simulation assignment places one PRO on the `hip2` joint of each leg, with standard DS3218 units on `hip1` and `knee`. This keeps the same actuator type at corresponding locations on all four legs. `hip2` is a test allocation for the sagittal leg joint. It is a hypothesis for evaluation, not a validated hardware choice.

## Simulation implementation

The PyBullet actuator model supports `standard`, `pro`, and `hybrid` configurations. Hybrid mode assigns the PRO model to one selected joint family on every leg. `pro_joint` accepts `hip1`, `hip2`, or `knee`, so the three four-PRO layouts can be compared without changing the robot geometry or gait.

The 6 V model currently estimates standard DS3218 stall torque and no-load speed by linear scaling from the 6.8 V endpoint. It interpolates the published DS3218 PRO endpoints at 5.0 V and 6.8 V. At 6 V, those equations estimate about 1.73 N·m and 5.44 rad/s for standard units, and about 2.20 N·m and 9.69 rad/s for PRO units. These are model inputs based on published endpoints, not measured loaded performance. The simulator still omits current sag, winding temperature, backlash, individual servo variation and mounting compliance.

## Compare allocations

Use the performance branch's existing Ubuntu / ROS 2 / PyBullet setup. Build and source the workspace first, then run all three candidate placements at the same gait settings and phases.

```bash
phases=(0 .125 .25 .375 .5 .625 .75 .875)
for joint in hip1 hip2 knee; do
  .venv/bin/python tools/speed_sweep.py --model hybrid --pro-joint "$joint" \
    --performance --speeds .45 .50 .55 .60 .65 .70 \
    --phases "${phases[@]}" --seconds 12 \
    > "hybrid-${joint}-performance.csv"
done
```

Compare each hybrid CSV with `--model standard` and `--model pro` runs under the same conditions. Review pass count, travel speed, drift, tilt, stopping displacement and resting drift. A speed increase alone is insufficient. Use the stress suite below to compare modeled torque saturation. Re-run the existing terrain, IMU and action checks after selecting an allocation. Keep the observed model and test limitations with any reported numbers.

The longer mechanical stress suite accepts the same model switches and reports per-joint modeled torque ceilings.

```bash
python3 tools/stress_performance.py --model hybrid --pro-joint hip2 walk transition sit twist
```

Run the same cases with `--model standard`, `--model pro`, and each hybrid joint family before comparing the allocations. The suite is accelerated PyBullet time and can take several minutes. It is not a thermal endurance test.

## Hardware work still required

No hardware is authorized by these simulation changes. Before fabrication or powered assembly, verify that both servo variants fit the intended mounts and horns, confirm their actual PWM pulse ranges and direction, identify a regulated supply range supported by both variants, and measure loaded current, temperature and position tracking. Validate branch wiring, connector and fuse ratings, fault cutoff and mechanical interference. Establish a conservative physical speed and duty limit from bench results before walking tests.

Until these checks are complete, keep the controller disarmed and do not treat the simulation's torque or speed estimates as hardware ratings. Existing C1 electronics describe twelve PRO units, so a mixed build requires its BOM, mounting, wiring and commissioning notes to be reviewed for the eight-standard / four-PRO allocation.
