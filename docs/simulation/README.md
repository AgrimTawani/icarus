# Simulation

Icarus flies the same mission harness in two simulators: Gazebo for repeatable tests, and AirSim for realistic city scenes.
Both use the same Drone API, decision loop and flight rules. Both fly the real ArduPilot program as SITL (software in the loop: it runs on your computer instead of on a drone).

| | Gazebo Harmonic | AirSim |
| --- | --- | --- |
| Best for | Repeatable tests with known answers | Realistic pictures of houses, streets and trees |
| Drone | Icarus's own model, `akshu_compact_sitl` | City scenes: AirSim's generic drone. Custom Unreal builds: Icarus7 |
| World | Project scenarios with fixed seeds | Packaged Unreal worlds |
| Wind | Yes, with turbulence and gusts | No |
| Landing check | Yes, with a simulated depth camera | No |
| Raw sensor recording | Yes | No |
| Decides whether a change is accepted | Yes | No |

Run one at a time. The AirSim launcher refuses to start while a Gazebo session is active.

Neither simulator gives exact object positions to the models. Every movement goes through the Drone API and ArduPilot. Icarus contains no AirSim movement command.

## Fly in Gazebo

```bash
# Terminal 1
./scripts/start-sim --profile edge-vision
# Terminal 2, after SIMULATOR READY
./scripts/start-autonomy --profile edge-vision
# Terminal 3, after ICARUS_DRONE_API_READY
./scripts/dcm-fly --profile edge-vision --runtime local
```

Leave out `--runtime local` to use the cloud runtime, which is the default. Add `--gui` to the first command to see the world.

`./scripts/sim` with no options does something different: it flies an automatic test and exits.

![Forward camera view of a grey building and three people](../assets/media/gazebo-people-building.jpg)

*Gazebo: the test building and people.*

Details: [Gazebo](GAZEBO.md).

## Fly in AirSim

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

Add `--gui` to the second command to see the city. The city download is licensed CC BY-NC 4.0 (credit required, non-commercial use only) and is not part of this repository.

**Use AC power.** On battery, the simulator stalls for 0.5 to 2 s at a time and surveys fail.

![Forward camera view of a street and a house](../assets/media/airsim-city.jpg)

*AirSim city: forward camera view. Scene from AerialVLN Simulators v2, CC BY-NC 4.0.*

Details: [AirSim](AIRSIM.md).

## Profiles

A profile is a short name for a ready-made Gazebo setup. List them with `./scripts/start-sim --list-profiles`.

| Profile | Scenario | Purpose |
| --- | --- | --- |
| `edge-vision` | `edge_people_building` | One building, four people; used for AI missions |
| `simulation-empty` | `empty_validation` | Still air, basic checks |
| `simulation-wind` | `wind_light` | Light wind |
| `simulation-obstacles` | `obstacle_course` | Obstacles |
| `simulation-adverse` | `adverse_combined` | Wind, obstacles and sensor faults together |
| `simulation-perception-stress` | `phase9_stress` | Wind and obstacles for planner tests |
| `hardware-bench`, `hardware-flight` | None | Reserved names; they refuse to start |

Source: [launch_profiles.json](../../config/simulation/launch_profiles.json). All scenarios: [simulation/scenarios](../../simulation/scenarios/README.md).

## Where the simulators differ

- The Gazebo LiDAR sees from 7° down to 52° up. The AirSim city LiDAR sees from 25° down to 10° up.
- Gazebo drains a battery model. `start-autonomy-airsim` reports a fixed 100 %, so test low battery in Gazebo.
- AirSim episodes have no raw sensor data, so they do not pass strict `--complete` replay.
- AirSim scenes have no known correct count of people or cars. Use Gazebo `edge-vision` when a test needs a known answer.

## Session files

| Simulator | Active session | Logs |
| --- | --- | --- |
| Gazebo | `logs/simulation/active_session.json` | `logs/simulation/` |
| AirSim | `logs/simulation/airsim_active_session.json` | The folder named in that file |

## More

| Page | Read it for |
| --- | --- |
| [Gazebo](GAZEBO.md) | Connections, sensors, accuracy, tests |
| [AirSim](AIRSIM.md) | Connections, city scenes, the Icarus7 drone |
| [Coordinate frames](COORDINATE-FRAMES.md) | Axes, units, motor order |
| [Aircraft](../vehicle/AIRCRAFT.md) | Parts, mass, dimensions |
| [Simulation operations](../guides/SIMULATION-OPERATIONS.md) | Day-to-day commands |
| [Episodes and evaluation](../architecture/EPISODES-AND-EVALUATION.md) | Recording and replay |
| [Project status](../reference/PROJECT-STATUS.md) | What is tested and what is not |
