# BORI S1 • ST3215-HS electronics

**Design review only. Hold fabrication and powered assembly.** F10 remains open. The power path, TVS, connectors, servo cable polarity, bus input thresholds, firmware timing, adapter clearance and mechanics need physical verification. The older PWM boards and Gerbers are incompatible.

| Build | Controller | Per leg | Quotation files |
|---|---|---|---|
| All PCB | One [35.56 × 66.04 mm central PCB](central/BORI.kicad_pro), 1.6 mm FR4, two layers, 1 oz | Four copies of the [28 × 31.5 mm leg board](leg/BORI.kicad_pro), 1.6 mm FR4, two layers, **2 oz** | [Core](quotes/S1-central-QUOTE-ONLY.zip) and [leg](quotes/S1-leg-QUOTE-ONLY.zip), quoted separately |
| Hybrid | One hand-wired isolated-pad board with 14 × 26 holes, 2.54 mm pitch | Same four leg PCBs | [Leg only](quotes/S1-leg-QUOTE-ONLY.zip) |

[Parts](BOM.csv) · [Controller schematic](review/central.pdf) · [Leg schematic](review/leg.pdf) · [Central copper](review/central-copper.pdf) · [Leg copper](review/leg-copper.pdf) · [Checks](review/checks.txt)

Download the folder and open [Assembly.html](Assembly.html) locally. The front and mirrored views use the [component pin map](central/pins.csv). Only the hybrid needs the [121 insulated links](central/wires.csv). The routed core uses the same hole positions. Use a 1.27 mm grid margin, USB at top, and clear B2 and M25 for 2.4 mm mounting holes. [Carrier](mechanical/carrier.stl) and [drill template](mechanical/print-100.svg) reuse the C1 mounting pattern. Dry fit with the actual lids, cables, USB plug and servo horns. Keep the carrier insulated and check height before soldering.

## Controller

U1 is a socketed Teensy 4.0. Fit two 1×14 socket strips D1–D14 and J1–J14. Grid positions are physical coordinates. Leave VIN and D4–D11 on the Teensy electrically open. USB supplies logic. Header drill is 0.95 mm on the core. Check pin tolerance. Mount leaded resistors, diode and bypass parts on the reverse using short formed leads across the scheduled hole pairs. Do not force wide component bodies into the grid. Observe LED cathodes at pin 1 and D1 band to 3V3. Keep Hall pull-ups unpopulated for analog inputs.

U3 is the [74LVC2G241DP](https://assets.nexperia.com/documents/data-sheet/74LVC2G241.pdf) on a **straight 1:1 TSSOP-8 to DIP-8 adapter**. Fit it before U1, pin 1 at F7 and pin 8 at I7. An adapter with side projections can foul the socket strips. Use a narrow low-profile adapter with extra clearance on the I side or place the IC on the reverse of its adapter with pin order preserved. Check clearance under U1, over the rear wiring and around C5. U2 uses a straight VSSOP-10 to DIP-10 adapter. Q1 uses a G/S/D SIP adapter.

| Interface | Connections |
|---|---|
| UART | D0 RX1 from U3.6, D1 TX1 to U3.5, D2 direction to U3.1 and U3.7. High drives through U3.3 and R61. Low receives via U3.2. |
| Stop | D14 → J1 normally closed auxiliary contact → R1 → RUN_OK, sensed by D3. Independent manual-reset stop must interrupt external servo power. |
| IMU | Rigid chassis-mounted BNO085, J2 pins 1–4 GND, 3V3, SDA D18, SCL D19. Verify breakout supply input and orientation. J3 shares I²C. Check parallel pull-ups. |
| Hall | J14/J24/J34/J44 pins GND, 3V3, analog signal to D23/D22/D21/D20. |
| Monitor | INA226 J6 external high-side shunt Kelvin +/−, both are sense wires. Protect both at the source. D15 alert, D13 fault LED, D12 buzzer driver. Monitor and buzzer are reserved, not safety trips. |
| Other | J4 logic UART4 and J5 shared GPIO. Neither connects to the actuator bus. |

## Leg boards

| Location | Core to J15 | Servo IDs at J11, J12, J13 |
|---|---|---|
| Front left | J101 | 1, 2, 3 |
| Front right | J102 | 4, 5, 6 |
| Back left | J103 | 7, 8, 9 |
| Back right | J104 | 10, 11, 12 |

Use short straight-through signal harnesses. Pins 1–3 are parallel branches of one serial DATA net, each feeding one servo through its own 47 Ω resistor. Pins 4 and 5 are RUN_OK and signal ground. Rotate the two right boards 180° in plane, keeping pin numbers matched. J11–J13 are **data, switched positive, ground** at the PCB. Verify cable order by continuity before connecting a servo. Provide keyed rated adapters as necessary. Never connect a PWM servo to these outputs.

Scope the assembled network at 1 Mbps with one device first. Check idle level, turnaround, contention, ringing, pull-up loading and backfeed with actuator power removed. The 3.3 V transmitter must meet the servo input threshold. The fanout and resistor choices require validation with the final harness. Stop if any check fails.

## Power review

Use external conversion with independent Pi and motor feeds. The [Waveshare HS specification](https://docs.waveshare.com/ST3215-HS_Servo_Motor) lists 6–12 V and 2.4 A stall current. A charged 3S pack can reach 12.6 V. Never feed it directly to J10. Use a regulated buck-boost supply with overvoltage protection, margin below the 12 V ceiling and a verified means of absorbing regenerative energy. The firmware commissioning window is 10.5–12.0 V. The 12 V simulation represents the upper endpoint.

Three simultaneous stalls give 7.2 A per leg and twelve give 28.8 A total. These are arithmetic scenarios, not approved ratings. Keep the pack fuse at the source, DC disconnect, reverse-polarity protection, cell monitoring and undervoltage cutoff, fused shunt sensing, separate branch fuses and independent manual-reset power cutoff. Use heavy positive and return wires per J10. Never route motor current through perfboard, USB or signal returns. Check return faults and harness strain relief.

Each leg retains back-to-back AO4407A devices, default-off gate bias, a 2N7002 driver, a 25 V bulk capacitor and a candidate SMBJ12A. The TVS cannot guarantee a 12 V ceiling. Verify actual clamp, inrush, switch SOA, connector current and thermal rise under load. F10 needs a coordinated fuse with adequate interrupt rating. Change footprint if necessary. Never bridge it. KiCad tests connectivity, not these physical properties.

Run `python3 verify.py` with KiCad 10 and `python3 leg/check.py` from this folder. The board libraries use pad-level envelopes for the socket adapters. Inspect their physical dimensions separately. See [firmware checks](../../firmware/README.md).
