# Gazebo

Gazebo is where Icarus proves a change. Every world has a fixed seed, every run is recorded, and every test has a pass or fail answer.

The drone is `akshu_compact_sitl`, a model of the [Icarus aircraft](../vehicle/AIRCRAFT.md): 4.4745 kg, with the planned cameras, LiDAR, GPS and flight controller as simulated sensors.

## Connections

![What connects to what in Gazebo](../assets/diagrams/gazebo-connections.png)

DCM is the AI decision part. gRPC carries messages between it and the Drone API. MAVLink is ArduPilot's message language.

| Port | Type | Purpose |
| --- | --- | --- |
| 50051 | TCP | Drone API |
| 5760 | TCP | ArduPilot MAVLink; only the Drone API connects during missions |
| 9002 | UDP | Motor commands and physics |
| 14562 | UDP | LiDAR, range and motion data for ArduPilot |
| 5600, 5601 | UDP | Forward and downward video |

Everything stays on `127.0.0.1`. `GZ_IP` is set to it, so Gazebo does not use Wi-Fi. `--video-destination` can send video elsewhere. Sources: [launcher](../../scripts/simulation/launch_compact.py), [Drone API starter](../../scripts/start-autonomy).

## Start and stop

```bash
./scripts/start-sim --profile edge-vision   # wait for missions
./scripts/sim --gui                         # automatic test flight
./scripts/sim --preflight-only              # checks only, never arms
./scripts/sim --seed 104                    # choose the seed
```

The automatic test flight arms, climbs to 3 m, measures a 10 s hover, moves 1 m north and 1 m east, returns, turns, lands and disarms.

What the launcher does:

1. Checks the ports are free and no other launcher runs.
2. Builds the drone model and starts Gazebo, ArduPilot, the sensor bridges and the recorder.
3. Waits for every sensor, reads back every ArduPilot parameter and waits for navigation.
4. Watches all of them. If one exits or goes stale, the run fails and everything stops.
5. On exit or Ctrl+C, stops its own processes and writes `launch.json`.

### Files from each run

Each run has its own folder in `logs/simulation/`.

| File | Contents |
| --- | --- |
| `result.json` | Test results (automatic flight) |
| `launch.json` | Outcome, input hashes, exit codes |
| `telemetry.jsonl` | Flight data |
| `sensors/*.pbstream` | Numeric sensor data; camera pixels are removed |
| `sensors/health.json` | Message counts and freshness |

Recording is slower than the sensors (for example, LiDAR at most 5 Hz) and is limited to 512 MiB per run.

## Sensors

Source: [vehicle model](../../simulation/models/akshu_compact_sitl/model.sdf). Positions are in metres from the drone's origin: X forward, Y left, Z up. Topics start with `/icarus/sensors/`.

| Real part | Position | Simulated as | Topics |
| --- | --- | --- | --- |
| Intel RealSense D435i, forward | 0.1199, 0, −0.008 | Colour and depth, 848×480 at 30 Hz; depth 0.3–10 m; motion sensor 200 Hz | `d435i/image`, `d435i/depth_image`, `d435i/points`, `d435i_imu` |
| Logitech BRIO, down | 0.101, 0, −0.0799 | Colour, 1280×720 at 30 Hz | `brio_down` |
| Landing depth (simulation only) | Same as BRIO | Depth, 320×180 at 15 Hz | `landing_depth_proxy/*` |
| Livox MID-360 LiDAR, top | 0.070, 0, 0.0795 | 500×40 rays at 10 Hz; 360°, −7° to 52°; 0.1–40 m; motion sensor 200 Hz | `mid360`, `mid360_imu` |
| ARK Flow, down | 0.055, 0, −0.1125 (range) | 8×4 rays at 20 Hz; 0.08–30 m; motion sensor 200 Hz | `ark_flow_range`, `ark_flow_imu`, `ark_flow/optical_flow` |
| Holybro H-RTK GPS | −0.091, −0.068, 0.044 | GPS 8 Hz, compass 50 Hz | `h_rtk_gnss`, `h_rtk_compass` |
| Pixhawk 6X Pro | 0, 0, 0.03345 | Three IMUs (500, 500, 200 Hz), compass 50 Hz, two barometers 30 Hz | `pixhawk_imu_{primary,secondary,tertiary}`, `pixhawk_magnetometer`, `pixhawk_barometer`, `pixhawk_barometer_secondary` |

ArduPilot itself reads a separate 1,000 Hz motion sensor. IMU means motion sensor. Rates are targets; a busy computer runs slower.

### How close to the real parts

| Part | Same | Different |
| --- | --- | --- |
| D435i | Colour plus depth, range limits | One shared field of view; no stereo errors or USB limits |
| BRIO | Resolution, frame rate | 90° view is approximate; no autofocus or exposure |
| MID-360 | 200,000 points per second, field of view, range | Even grid instead of Livox's changing pattern; no fog, sun or reflectivity |
| ARK Flow | Range, beam width | Motion is calculated from BRIO pictures; not ARK's own chip |
| H-RTK | 8 Hz, 1 cm noise | No base station, reflections or lost fix |
| Pixhawk | Same number of sensors | No chip-level behaviour; ArduPilot uses its own simulated GPS, compass and barometer |

Wiring, radio links, power noise and computer overheating are not simulated. The landing check reads the simulation-only depth sensor, never the BRIO.

Part specifications: [D435i](https://www.intel.com/content/www/us/en/products/sku/190004/intel-realsense-depth-camera-d435i/specifications.html), [D400 datasheet](https://cdrdv2-public.intel.com/841984/Intel-RealSense-D400-Series-Datasheet.pdf), [BRIO](https://www.logitech.com/content/dam/logitech/en_us/video-collaboration/pdf/brio-datasheet.pdf), [MID-360](https://www.livoxtech.com/mid-360/specs), [ARK Flow](https://docs.arkelectron.com/products/sensor/ark-flow), [H-RTK](https://docs.holybro.com/gps-and-rtk-system/zed-f9p-h-rtk-series/specification), [Pixhawk 6X Pro](https://docs.holybro.com/autopilot/pixhawk-6x-pro/technical-specification).

The model builder converts GPS noise from metres to degrees to work around [a Gazebo bug](https://github.com/gazebosim/gz-sensors/issues/325).

## Motors

![How motor commands reach Gazebo](../assets/diagrams/gazebo-motors.png)

The motor bridge turns ArduPilot outputs into rotor speeds using the motor maker's thrust points up to 70 % throttle. Rotors speed up in 40 ms and slow down in 80 ms. Those times and the torque ratio (0.016 m) are estimates. Landing contact uses simple skids; propeller strikes are not simulated.

## Cameras

`./scripts/view-camera` shows both cameras. Each feed is 640×480 at 30 frames per second. Routine recording keeps no camera pixels.

## Sensor data sent to ArduPilot

`start-sim` starts a [bridge](../../scripts/simulation/autopilot_sensor_bridge.py) that sends three sensors to ArduPilot. It never arms or moves the drone. Settings: [gazebo_sensors.parm](../../simulation/parameters/gazebo_sensors.parm), loaded only in Gazebo.

| Source | ArduPilot use |
| --- | --- |
| Level slice of the MID-360 | Distance in 72 directions, for stopping near obstacles |
| ARK Flow rays | Distance to the ground |
| Motion from downward pictures | Extra speed estimate |

GPS and barometer stay the main position sources. ArduPilot's own obstacle stopping works on velocity commands, not on position targets. Icarus's clearance checks cover position flight; see [Safety](../architecture/SAFETY.md).

The local planner checks straight lines between points. The drone must therefore settle at each detour corner before it starts the next line.

## Test results

Sensor flights on 2026-10-02, **one flight per world**. Truth comes from Gazebo and is used only for scoring.

| World | Passed | Height at hover | Gazebo truth |
| --- | --- | --- | --- |
| `edge_people_building` | Movement, 90° turn, loss and recovery of LiDAR, range and flow, stop near obstacle, landing | 3.00 m | 3.009 m |
| `wind_light` (1.5 m/s) | Movement, 90° turn, the same sensor losses, landing | 3.00 m | 3.006 m |

The closest distance while stopping near the obstacle was 2.08 m. The launcher fault suite passed all 11 checks, including a crashed bridge, stale sensors and a second launcher. No drone was armed in those.

Mission results: [evaluation](../research/EVALUATION.md).

## Run the tests

With no other simulator running:

```bash
./.venv/bin/python scripts/simulation/build_akshu_compact.py
./.venv/bin/python scripts/simulation/build_compact_flight.py
./.venv/bin/python scripts/simulation/test_compact_model.py
./scripts/simulation/validate_sdf.sh
/usr/bin/python3 scripts/simulation/test_akshu_sensors.py
/usr/bin/python3 scripts/simulation/test_phase4_sensors.py --duration 10
/usr/bin/python3 scripts/simulation/test_compact_launcher.py
ICARUS_MOTOR_TEST_MODEL="$PWD/simulation/models/akshu_compact_sitl/model.sdf" \
  /usr/bin/python3 scripts/simulation/test_mark4_motors.py
```

The sensor flight needs `./scripts/start-sim --profile edge-vision` in another terminal. Do not run `dcm-fly` at the same time:

```bash
third_party/ardupilot/.venv/bin/python scripts/simulation/test_autopilot_sensors.py \
  --fly --faults --proximity-stop
```

Check one recording with `/usr/bin/python3 scripts/simulation/inspect_flight_recording.py logs/simulation/<run>`.
