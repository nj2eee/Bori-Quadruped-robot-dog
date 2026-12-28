# Bori PWM controller · Revision B · two layers

**Prototype for electrical and mechanical review. Hold fabrication and battery operation.** No physical board has been built. Fuse selection, transient response, power-path temperatures, harness protection, reset behavior and enclosure fit require validation. Both regulators are external.

![KiCad top view](review/Bori.png)

Open [BORI.kicad_pro](BORI.kicad_pro) in KiCad 10. Keep the two library tables, symbol file and BORI.pretty directory with the project. The front silk carries the requested NJ2 - nj2eee signature, GitHub mark and Bori name. The GitHub mark identifies the repository owner’s handle. It is a trademark of GitHub.

[Electrical schematic](review/Schematic.pdf) · [Layer plots at 2:1](review/Layers.pdf) · [Actual-size fit template](review/Fit-check.pdf) · [Assembly view](review/Angle.png) · [STEP, gzip compressed](review/Bori.step.gz) · [BOM](BOM.csv) · [Pin map](Pin-map.csv)

## Revision B review

KiCad 10.0.9. The 97 footprints, their positions and pad nets, board edges, mounting holes, BOM, connector pin map and all 56 wide positive servo segments match Rev A. The thin source-sense connections to the four MOSFET gate pull-ups were rerouted. The two dedicated planes from Rev A are gone. Ground stitching joins the pours and the bottom has a local return corridor for each leg. Changes in return impedance, coupling and heat spreading require bench comparison.

Run `python3 review_layout.py` after filling and saving the board. It compares against the sibling `bori_pwm` directory when present. The return test samples a 0.05 mm grid of bottom GND fill inside each leg, subtracts drill bores and checks a connected route between the feed and each header. It does not establish minimum return cross-section, temperature rise, signal integrity or ampacity. See [layout checks](review/Layout.txt) and [pin checks](review/Firmware.txt).

### Quote only

Request one design, five separate boards, 93.980 × 70.612 mm, FR4, 1.6 mm, two layers, 2 oz finished copper on both sides, 0.20 mm minimum trace and gap, 0.30 mm via drill, 0.60 mm via diameter. Request green mask both sides, white front legend, covered vias, lead-free HASL subject to U2 pad review, electrical testing and manual production-file approval. Confirm the fabricator accepts 0.20 mm gaps at U2 and the four routed 3.2 mm internal circles. Review the preview for both copper layers, both solder masks and the complete outline. No controlled impedance, gold fingers, edge plating or panelization.

The unpopulated fuse locations F10/F20/F30/F40 are intentional holds. The 3D preview includes placeholder parts and optional pull-ups. Follow BOM population flags. Do not use the render as an assembly list.

## Architecture

U1 accepts a USB-powered Teensy 4.0 in two 14-way sockets, USB toward the top edge. VIN is intentionally isolated. The Raspberry Pi 5, its active cooler, the HP webcam/microphone, Kreo USB receiver, MAX98357A and speaker, STM32F401 and two OLEDs remain on the Pi side. The Pi and Teensy exchange data over USB. See the [body firmware](../../firmware/README.md), [face wiring](../../firmware/bori_face/README.md) and [audio setup](../../docs/voice.md). No battery or 5 V Pi power flows through the Teensy sockets. No PCA9685, serial bus servos or buck converters are fitted.

Four identical zones each supply three positional DS3218 PRO servos. Each cable feed goes through a 1206 fuse footprint and two common-source AO4407A P-channel MOSFETs. Opposed body diodes inhibit reverse conduction when off. A 10 kΩ source-to-gate resistor turns the pair off. A 2N7002 pulls the pair's gates down on a valid RUN_OK signal. Each branch has a 47 kΩ control pull-down, 470 µF bulk capacitor and SMBJ6.0A transient suppressor. Each PWM output has a 1 kΩ series resistor. A series resistor limits current, but cannot guarantee isolation or prevent all backfeed. Verify pulse shape, 3.3 V input compatibility and power-off leakage on the purchased servos.

### External harness required

```text
3S positive -> pack fuse near pack -> DC disconnect -> reverse-polarity protector
    -> K+ [external four-terminal 1 mΩ high-side shunt] K- -> protected splitter
       |-- Pi branch fuse -> external Pi 5 USB-C PD source -> Pi 5
       '-- servo branch fuse -> independent latching DC cutoff with manual restart
              -> external regulated 6 V supply -> four protected output cable pairs
                |-- J10 -> F10 -> FL switch -> J11 / J12 / J13
                |-- J20 -> F20 -> FR switch -> J21 / J22 / J23
                |-- J30 -> F30 -> BL switch -> J31 / J32 / J33
                '-- J40 -> F40 -> BR switch -> J41 / J42 / J43

Pack negative -> rated common return block -> both converter returns
Servo regulator negative -> individual heavy returns to all four feed connectors
Normally closed auxiliary stop contact -> J1 pins 1 and 2 (dry contact only)
Protected Kelvin sense pair from shunt -> J6 pins 1 and 2
```

- Use the 3S 4200 mAh pack only with appropriate cell-level monitoring, charging and undervoltage protection. Select a reverse battery protector, wire, terminals, fuses, shunt and disconnects for actual pack fault energy. The pack fuse, reverse protection upstream of both converters, branch protection, shunt and power disconnect are **external harness parts**. The PCB's MOSFETs cannot protect the external converters, J6 or a reversed shared ground. Use keyed, insulated harnesses.
- The Pi branch should support Pi 5 USB-C negotiation, including a 5 V / 5 A profile where required. The servo branch requires regulated 6 V with validated surge capacity. Never apply 3S to a leg feed. Do not parallel regulator outputs. Each servo feed needs its own return even though board grounds are common. Keep motor return current out of the USB cable. Verify ground continuity before connecting logic.
- F10, F20, F30 and F40 are **unrated, unpopulated until selected**. Measure inrush, normal and fault current, then coordinate time-current curves, interrupt ratings and derating with wire, terminal, connector, MOSFET, PCB and upstream fuse limits. Change the footprint and copper if the required part will not fit. Never bridge these positions. The TVS clamp voltage can exceed the servo's absolute limit. It does not replace regulator overvoltage protection. Verify overshoot and regenerative braking with an oscilloscope.
- J1 is a secondary logic interlock. The independent stop must remove servo power even if a switch fails short or firmware hangs. Opening J1 breaks D14 to RUN_OK. **Reclosing J1 while D14 is high can re-enable all four switches.** Use a separate manual-reset power interlock that prevents automatic restart. Disarm before resetting it. Support the robot when isolating power. Capacitors retain charge after shutdown.

## Connector map

Front view with the signature at top left. Square pad is pin 1. The 2.54 mm headers are unkeyed. Check polarity before mating and retain cables against vibration.

| Leg | 6 V feed | Hip 1 | Hip 2 | Knee | Analog foot |
|---|---|---|---|---|---|
| Front left | J10 | J11 D2 | J12 D1 | J13 D0 | J14 D23 |
| Front right | J20 | J21 D5 | J22 D4 | J23 D3 | J24 D22 |
| Back left | J30 | J31 D8 | J32 D7 | J33 D6 | J34 D21 |
| Back right | J40 | J41 D11 | J42 D10 | J43 D9 | J44 D20 |

| Interface | Pin order |
|---|---|
| Four cable feeds | 1 regulated +6 V, 2 GND. Soldered wire holes 2 mm diameter, 5 mm pitch. Add strain relief. |
| Servo headers | 1 PWM, 2 switched +6 V, 3 GND. Check plug width against 2.54 mm row pitch. |
| Hall headers | 1 GND, 2 3V3, 3 analog OUT. Only 3.3 V-compatible sensors. R15/25/35/45 omitted by default. |
| J1 auxiliary stop | 1 D14 ARM, 2 LOOP via R1 to RUN_OK. No external voltage. |
| J2 BNO085, J3 expansion | 1 GND, 2 3V3, 3 D18 SDA, 4 D19 SCL. Check combined bus pull-ups before fitting R3/R4. |
| J4 UART4 | 1 GND, 2 3V3, 3 D17 TX, 4 D16 RX. Cross TX and RX to peer. |
| J5 shared GPIO | 1 GND, 2 3V3, 3 D15 INA alert, 4 D13 fault LED. Observe only while these functions are in use. |
| J6 high-side measurement | 1 K+ supply side, 2 K− load side. **Both pins are battery-positive sense leads. Neither is GND.** Protect each lead at the source. |

The external shunt carries pack current. J6 carries sense current only. U2 uses I²C address 0x40. R6/R7 and C4 filter the sense pair. The INA226 measures pack voltage downstream of the shunt, not cell voltages. A nominal 1 mΩ shunt gives 1 mV/A. Verify calibration, common-mode range, reverse protection and dissipation before use. Do not put the battery on the sensor or servo headers.

## Validation and assembly

- Board outline 93.980 × 70.612 mm. Four 3.2 mm routed holes copied from the [Pavlov reference](../pavlov/electronics/pavlov_mini_electronics_board/pavlov_mini_electronics_board.kicad_pcb). Centres in mm from upper left, positive Y down, are (26.924, 12.192), (27.432, 57.912), (77.216, 66.040) and (77.216, 4.064). Print the fit template at 100% without scaling. Confirm both dimensions and check the cover, posts, cable bends and USB access with a mock-up. Use insulating hardware. The STEP and renders show sockets and representative packages, excluding the removable Teensy, cables and external modules.
- Two layers with nominal 70 µm (2 oz) finished copper on each side. Both faces carry ground pours and routed traces. Front carries the high-current positive servo paths. The 3V3 rail is routed. Nominal thickness 1.6 mm. Minimum routing width and spacing 0.20 mm, vias 0.60/0.30 mm. Confirm the finished copper, fine-pitch solder mask and stackup with the fabricator. No current rating is established. Check fuse necks, source pads, single header pins and return paths under simultaneous load. Verify actual land patterns, diode bands, opposite SO-8 orientations, component heights and connector ratings before release.
- D2 indicates 3V3. D3 indicates the enable request, not measured motor voltage. D4 and BZ1 are software-controlled on D13 and D12 respectively. Existing motion firmware does not yet implement the INA226, battery alarms, D4 or buzzer diagnostics. Keep total 3.3 V load within the Teensy regulator budget, including the buzzer, LEDs, IMU, Hall sensors and any expansion.
- The separate [bench sketch](bench_check/bench_check.ino) holds D14 low and D0–11 as inputs. With **all power feeds and motors disconnected, J1 open**, it pulses the buzzer and LED, checks the INA226 ID, and prints raw readings and Hall ADC counts. A floating J6 gives meaningless readings. This sketch temporarily replaces body firmware if flashed. No device was flashed during design.
- First test continuity and polarity with power disconnected. Check logic over USB alone. Then test a single protected leg using a current-limited bench source and dummy load, keeping the robot supported. Confirm off at boot, stop, reset, brownout and stale command. Check switching transients, off-state leakage, inrush, heat and ground drop before adding loads. Test fault containment and manual re-arm with all legs. Do not use the LiPo until these checks pass.

Run `python3 verify.py` from this directory with KiCad 10 installed. The script runs ERC and DRC with zone refill and schematic parity, then checks the exported nets against the motor and Hall pin arrays and the expected power paths. See [ERC](review/ERC.txt) and [DRC](review/DRC.txt) for the recorded checks. These tests do not measure thermal, electrical or mechanical performance.

### Design references

[PJRC Teensy 4.0 electrical limits](https://www.pjrc.com/store/teensy40.html) · [Teensy pin card](https://www.pjrc.com/teensy/card10a_rev2_web.pdf) · [AO4407A](https://www.aosmd.com/sites/default/files/res/datasheets/AO4407A.pdf) · [TI INA226](https://www.ti.com/lit/ds/symlink/ina226.pdf) · [Littelfuse SMBJ](https://www.littelfuse.com/~/media/electronics/datasheets/tvs_diodes/littelfuse_tvs_diode_smbj_datasheet.pdf.pdf)
