# Simulation

Icarus flies in two simulators. A simulator is a program that imitates the drone, its sensors and the world. Icarus has only flown in simulation, and nothing is approved for real flight.

| | Gazebo Harmonic | AirSim |
| --- | --- | --- |
| Main use | Repeatable tests | Realistic city pictures |
| Drone | Icarus's own model, `akshu_compact_sitl` | City scenes: AirSim's generic drone. Blocks world: can use the custom Icarus7 drone |
| World | Project scenarios with fixed seeds | Packaged Unreal worlds |
| Physics and sensors | Gazebo | AirSim |
| Flight controller | ArduPilot SITL | ArduPilot SITL |
| Wind tests | Yes | No wind component |
| Landing assessment | Yes, with a simulated depth sensor | No |
| Raw sensor recording | Yes | No |
| Used to accept changes | Yes | No |

SITL means "software in the loop": the real ArduPilot program running on your computer instead of on the drone.

The two cannot run together. The AirSim launcher refuses to start while a Gazebo session is active.

## What stays the same

Both use the same Drone API, safety rules, decision loop and ArduPilot. No AirSim movement command exists in Icarus, so models cannot bypass ArduPilot. The bridge and client only read sensors.

Simulator truth (exact object positions) is never given to the models.

## Gazebo

### Start it

```bash
# Terminal 1
./scripts/start-sim --profile edge-vision
# Terminal 2, after SIMULATOR READY
./scripts/start-autonomy --profile edge-vision
# Terminal 3, after ICARUS_DRONE_API_READY
./scripts/dcm-fly --profile edge-vision --runtime local
```

Leave out `--runtime local` to use the cloud, which is the default. Add `--gui` to the first command to see the world.

`start-sim` waits for you to connect. `./scripts/sim` with no options is different: it runs an automatic test flight and exits.

![Forward camera view of a grey building and three people](../assets/media/gazebo-people-building.jpg)

*Gazebo, 19 October 2026: the test building and people.*

### What connects to what

```mermaid
flowchart LR
    DCM["DCM<br/>Python"] -->|"gRPC 50051"| API["Drone API"]
    API -->|"MAVLink TCP 5760"| SITL["ArduPilot SITL"]
    SITL <-->|"JSON physics<br/>UDP 9002"| GZ["Gazebo"]
    GZ -->|"sensor topics"| BR["Sensor bridge"]
    BR -->|"MAVLink UDP 14562"| SITL
    GZ -->|"LiDAR topic"| API
    GZ -->|"camera and depth topics"| DCM
    GZ -->|"video UDP 5600, 5601"| VIEW["Video viewer"]
```

gRPC is the message system between the DCM and the Drone API. MAVLink is the message language used by ArduPilot.

| Port | Type | Purpose |
| --- | --- | --- |
| 50051 | TCP | Drone API |
| 5760 | TCP | ArduPilot MAVLink; only the Drone API should connect during missions |
| 9002 | UDP | Motor commands and physics between ArduPilot and Gazebo |
| 14562 | UDP | LiDAR, range and flow data from the bridge to ArduPilot |
| 5600, 5601 | UDP | Forward and downward video |

All use the local computer (`127.0.0.1`). The video target can be changed with `--video-destination`. Sources: [launcher](../../scripts/simulation/launch_compact.py), [Drone API starter](../../scripts/start-autonomy).

### Sensor topics

Defined in the [vehicle model](../../simulation/models/akshu_compact_sitl/model.sdf):

| Topic | Sensor | Rate (Hz) |
| --- | --- | --- |
| `/icarus/sensors/d435i/image`, `/icarus/sensors/d435i/depth_image` | Forward camera and depth | 30 |
| `/icarus/sensors/brio_down` | Downward camera | 30 |
| `/icarus/sensors/landing_depth_proxy/depth_image` | Landing depth, simulation only | 15 |
| `/icarus/sensors/mid360` | LiDAR | 10 |
| `/icarus/sensors/ark_flow_range` | Downward distance | 20 |
| `/icarus/sensors/ark_flow/optical_flow` | Motion over ground, worked out from the downward camera | Not a native sensor |
| `/icarus/sensors/h_rtk_gnss` | GPS | 8 |
| `/icarus/sensors/pixhawk_imu_primary` | Motion sensor (IMU) | 500 |
| `/icarus/sensors/pixhawk_barometer` | Air pressure | 30 |
| `/icarus/sensors/h_rtk_compass` | Compass | 50 |

The model also has spare IMUs, a second compass and a second barometer. Rates are targets; a busy computer may run slower. These sensors imitate chosen hardware. They are not exact copies. See [hardware fidelity](GAZEBO-HARDWARE-FIDELITY.md).

### Profiles

A profile is a short name for a ready-made setup. List them with `./scripts/start-sim --list-profiles`.

| Profile | Scenario | Purpose |
| --- | --- | --- |
| `simulation-empty` | `empty_validation` | Still air, basic checks |
| `simulation-wind` | `wind_light` | Light wind |
| `simulation-obstacles` | `obstacle_course` | Obstacles |
| `simulation-adverse` | `adverse_combined` | Wind, obstacles, sensor faults |
| `simulation-perception-stress` | `phase9_stress` | Wind and obstacles for planner tests |
| `edge-vision` | `edge_people_building` | One building, four people; used for AI missions |
| `hardware-bench`, `hardware-flight` | None | Reserved; they refuse to start |

Source: [launch_profiles.json](../../config/simulation/launch_profiles.json). Its text for `edge-vision` still mentions an older vision model. The current one is in [MODELS.md](../architecture/MODELS.md).

### Scenarios

Run any scenario with `./scripts/start-sim --scenario <name>`. Files are in [simulation/scenarios](../../simulation/scenarios/README.md).

| Scenario | Seed | Wind (m/s) | Special feature |
| --- | --- | --- | --- |
| `empty_validation` | 42 | None | Still air |
| `golden_run` | 7 | None | Standard scripted flight |
| `wind_light` | 51 | 1.5 | Steady wind |
| `wind_gusting` | 53 | 3 | Gusts |
| `wind_direction_change` | 54 | 2.5 | Changing direction |
| `wind_strong` | 52 | 5 | Strong wind |
| `wind_limit_reject` | 55 | 8 | Must be refused before start |
| `obstacle_course` | 61 | None | 6 obstacles |
| `adverse_combined` | 71 | 2 | 3 obstacles, GPS delay, LiDAR dropout |
| `phase9_stress` | 97 | 4 | 6 obstacles |
| `mavlink_loss` | 81 | None | 3 s link loss |
| `mavlink_delay` | 82 | None | 250 ms delay for 3 s |
| `edge_people_building` | 4050 | None | Building north, 4 people |
| `edge_people_building_north`, `edge_people_building_south` | 4050 | None | Same world; the drone starts facing north or south instead of east |

A fixed seed repeats the random wind pattern. It does not make the whole run identical, because computer timing varies.

`start-autonomy --profile edge-vision` accepts only `edge_people_building`. For the variants, start the Drone API with no profile.

## AirSim

### Start it

```bash
./scripts/fetch-airvln-environments   # one time, about 35 GB
./scripts/start-airsim-realistic --scene 6
# second terminal
./scripts/start-autonomy-airsim
# third terminal
./scripts/dcm-fly --runtime local
# when finished
./scripts/stop-airsim
```

Add `--gui` to the second command to see the city. Scene 6 is the default. The city download has a non-commercial licence (CC BY-NC 4.0) and is not part of this repository.

![Forward camera view of a street and a house](../assets/media/airsim-city.jpg)

*AirSim city, 24 October 2026: forward camera view. Scene from AerialVLN Simulators v2, CC BY-NC 4.0.*

Other starts:

- `./scripts/start-airsim-stack --binary <file>`: any AirSim world with ArduPilot.
- `./scripts/start-airsim-icarus7`: custom drone, after packaging that world.
- `./scripts/start-airsim`: simulator only. It has no ArduPilot, so it cannot fly missions.

**Use AC power.** On battery, AirSim paused for 0.5 to 2 s at a time and surveys failed.

### What connects to what

```mermaid
flowchart LR
    DCM["DCM<br/>Python"] -->|"gRPC 50051"| API["Drone API"]
    API -->|"MAVLink TCP 5760"| SITL["ArduPilot SITL"]
    SITL <-->|"UDP 9002, 9003"| AS["AirSim<br/>Unreal world"]
    AS -->|"RPC 41451<br/>LiDAR"| BR["Sensor bridge<br/>read only"]
    BR -->|"UDP 41452"| API
    AS -->|"RPC 41451<br/>pictures and depth"| DCM
```

| Port | Type | Purpose |
| --- | --- | --- |
| 50051 | TCP | Drone API |
| 5760 | TCP | ArduPilot MAVLink (serial port 1) |
| 14550 | UDP | ArduPilot serial port 0 sends here; the Drone API does not use it |
| 9002, 9003 | UDP | ArduPilot and AirSim motor/sensor exchange |
| 41451 | TCP | AirSim API (RPC, remote calls) |
| 41452 | UDP | LiDAR bridge to Drone API |

Sources: [stack launcher](../../scripts/simulation/airsim/start_stack.py), [LiDAR bridge](../../scripts/simulation/airsim/sensor_bridge.py), [settings](../../config/simulation/airsim/settings.realistic-city.json).

The bridge sends up to 5,400 points per packet, 10 times per second by default. If a scan is larger, it keeps evenly spaced points from the whole circle.

The city settings have two LiDARs. A small one (8 channels) goes to ArduPilot. A denser one, `IcarusLidar` (16 channels), goes to Icarus. ArduPilot's AirSim link stalls on large scans. Worlds without `IcarusLidar` use `Lidar1` for both.

AirSim needs a working `systemd --user` service manager, which runs ArduPilot in the background.

### Which drone flies where

| World | Drone | Status |
| --- | --- | --- |
| AirVLN cities | Generic AirSim drone | Full AI missions flown |
| Blocks | Custom Icarus7 | Hovered at 5 m under ArduPilot on 2026-10-24 |
| AirVLN cities | Custom Icarus7 | Not possible: the cities are already compiled |

The custom drone has not flown a full AI mission in a realistic windy city. See [Icarus7 readiness](AIRSIM-ICARUS7-READINESS.md).

## Differences and limits

- A result in one simulator does not prove the other. Vehicles, cameras and physics differ.
- The Gazebo LiDAR sees higher up (+52 degrees). The AirSim city LiDAR sees lower down (-25 degrees).
- Gazebo battery level comes from its battery model. `start-autonomy-airsim` reports a fixed 100 %, so AirSim cannot test low battery.
- AirSim episodes lack raw sensors and cannot pass strict `--complete` replay.
- AirSim has no reviewed truth for people or car counts.
- Surveys do not fly around tall objects. At 20 m in city scene 6 the safety layer often stops them.
- Simulated sensors are not calibrated against real ones.
- No real-hardware launcher exists.

## Where session data goes

| Simulator | Active session file | Run logs |
| --- | --- | --- |
| Gazebo | `logs/simulation/active_session.json` | `logs/simulation/` |
| AirSim | `logs/simulation/airsim_active_session.json` | Folder named in that file |

## More documents

| Document | Read it for |
| --- | --- |
| [AIRSIM-SIMULATION.md](../architecture/AIRSIM-SIMULATION.md) | AirSim design and early test record |
| [AIRSIM-ICARUS7-READINESS.md](AIRSIM-ICARUS7-READINESS.md) | Custom drone status |
| [GAZEBO-HARDWARE-FIDELITY.md](GAZEBO-HARDWARE-FIDELITY.md) | What each Gazebo sensor imitates |
| [COMPACT-FLIGHT.md](COMPACT-FLIGHT.md) | Gazebo drone flight tests |
| [AKSHU-COMPACT.md](AKSHU-COMPACT.md) | Drone body and layout |
| [COORDINATE-FRAMES.md](COORDINATE-FRAMES.md) | Axes, units, conversions |
| [PHASE-8-ACCEPTANCE.md](PHASE-8-ACCEPTANCE.md) | Drone API test record |
| [PHASE-9-ACCEPTANCE.md](PHASE-9-ACCEPTANCE.md) | Perception and planner test record |
| [PHASE-10-EPISODES.md](PHASE-10-EPISODES.md) | First episode and replay record |
| [Episodes and evaluation](../architecture/EPISODES-AND-EVALUATION.md) | Current recording and replay |

The older records describe the system on their own dates. Where they differ from this page, follow the code.
