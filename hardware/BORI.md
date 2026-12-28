> **ST3215-HS branch** — use [S1 serial hardware](st3215_hs/README.md). The PWM projects below are historical and incompatible.

# BORI electronics

Choose one controller layout. All three use a Teensy 4.0 with direct PWM for twelve DS3218 PRO servos and external converters. The Raspberry Pi runs ROS 2.

| Design | Project and assembly notes | Gerbers for quotation only |
|---|---|---|
| C1 hybrid | [Four identical leg boards and one central perfboard](bori_hybrid/README.md) | [One leg design, 2 oz](quotes/BORI-C1-Gerbers-QUOTE-ONLY.zip) |
| Rev B | [Two-layer controller, 2 oz](bori_pwm_rev_b/README.md) | [Rev B](quotes/Bori-Rev-B-2L-QUOTE-ONLY.zip) |
| Rev A | [Four-layer controller](bori_pwm/README.md) | [Rev A](quotes/Bori-Rev-A-QUOTE-ONLY.zip) |

**Hold fabrication.** Fuse selection, connector ratings, mechanical clearance with wiring, current, thermal and fault testing remain open. Keep the physical power disconnect and branch protection. The C1 centre is hand wired. Download the directory and open [Assembly.html](bori_hybrid/Assembly.html) locally for both sides. Use the [pin schedule](bori_hybrid/central/pins.csv) and [wire list](bori_hybrid/central/wires.csv) during inspection.

## External BNO085

Mount the IMU rigidly near the body centre, clear of the speaker, magnets, converters and servo power wiring. Record how the printed axes align with the chassis. Allow clearance for the cable and secure it against vibration. Header direction alone does not determine the sensor axes.

With power disconnected, trace J2 by signal. Pin 1 is GND, pin 2 is 3.3 V, pin 3 is SDA (Teensy D18) and pin 4 is SCL (D19). Check the actual breakout supply input, voltage compatibility, pull-ups, continuity and solder joints before powering. Do not assume the breakout header follows J2 order.

Keep servo power isolated while checking IMU readings. Confirm neutral, nose-up and side tilt against the expected axes and signs before enabling feedback. Simulation cannot validate the physical mounting or calibration.
