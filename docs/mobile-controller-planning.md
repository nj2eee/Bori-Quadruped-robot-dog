# Bori mobile controller planning

## Scope
Planning proposals from the project architecture discussion. Features remain subject to hardware selection and validation.

## Connectivity
Install the app through an app store or authorized distribution link. Use local Wi-Fi or a robot-hosted hotspot for offline control. Consider authenticated, encrypted remote access later. Require a safe onboard response to lost or stale commands and deliberate rearming after a safety stop.

## Proposed features
- Joystick for speed, direction and turning
- Gait selection, including stand, sit, walk and trot where supported
- Dashboard for battery, temperature, speed and connection status
- Emergency stop request and fault alerts
- Live camera and obstacle display
- Position, heading and movement history
- Live 3D model driven by joint encoders and IMU orientation
- Diagnostics, activity logs and control profiles
- Optional motion recording and replay with safety checks
- Waypoint planning and autonomous navigation in a defined area
- Secure firmware updates with validation and recovery

## Architecture
The app sends high-level motion requests over local Wi-Fi to the onboard computer. The onboard computer handles communications, perception, localization and telemetry. A real-time controller handles gait execution, balance, motor commands and safety monitoring through motor drivers. Keep stabilization and fault handling independent of the phone connection.

Three actuated joints per leg would imply 12 motors. The final count depends on the mechanical design.

## Joystick and 3D visualization
Show requested motion in a clearly identified preview. Use actual joint angles and body orientation for live visualization. Interpolate telemetry for smooth rendering and indicate stale data. Validate movement direction, joint conventions and synchronization against the physical robot.

## Hardware risks and mitigations
- Power draw and voltage sag — measure under load, size the battery and distribution appropriately, and use rated regulators and wiring.
- Motor heat — monitor temperatures and limit sustained torque.
- Falls — test progressively, use IMU feedback and define fall detection and recovery.
- Wireless interference — prioritize control traffic, detect stale commands and test disconnection behavior.
- Video load — adapt resolution and frame rate and prioritize onboard control.
- Localization drift — combine suitable sensors and compare estimates with measured movement.
- Obstacle blind spots — assess coverage and confidence, reduce speed when uncertain.
- Compute heat — monitor temperatures and limit workloads.
- Electrical noise and vibration — improve grounding, cable routing, mounting, filtering and connector retention.

## Safety
Provide a physical emergency stop, an app stop request, joint limits, battery protection and onboard fault monitoring. Define and test a safe state for each fault, including communication loss. Test with support and controlled separation from people and pets.

## Development sequence
1. Test one motor and driver with current and temperature monitoring.
2. Test one leg within joint limits.
3. Assemble four legs and validate supported standing.
4. Validate low-speed walking and fault handling.
5. Connect the app and test joystick commands and connection loss.
6. Add telemetry and diagnostics.
7. Add video and live 3D visualization without disrupting control.
8. Validate localization against measured motion.
9. Test obstacle handling and waypoint navigation in a controlled area.

## Open decisions
Robot dimensions, mass, joint design, motor ratings, battery capacity, sensor selection and computing hardware remain to be established. Runtime, power budget, latency targets and navigation capability require measurement and validation.
