# Scenarios

A scenario is one repeatable test: a world, a wind, faults, a mission and the limits it must pass. Each one is a JSON file in this folder with a fixed seed.

Run one:

```bash
./scripts/sim --scenario empty_validation       # fly the test and exit
./scripts/sim --scenario wind_gusting --gui
./scripts/start-sim --scenario obstacle_course  # wait for missions
```

| Scenario | Seed | Wind (m/s) | What is special |
| --- | --- | --- | --- |
| `empty_validation` | 42 | None | Still air, open ground |
| `golden_run` | 7 | None | Standard scripted flight |
| `wind_light` | 51 | 1.5 | Steady wind |
| `wind_strong` | 52 | 5 | Strong wind |
| `wind_gusting` | 53 | 3 | Gusts |
| `wind_direction_change` | 54 | 2.5 | Wind turns |
| `wind_limit_reject` | 55 | 8 | Above the wind limit; must be refused before Gazebo starts |
| `obstacle_course` | 61 | None | 6 obstacles; open and narrow routes |
| `adverse_combined` | 71 | 2 | 3 obstacles, gusts, GPS delay, LiDAR dropout, 35 % battery |
| `mavlink_loss` | 81 | None | Control link lost for 3 s |
| `mavlink_delay` | 82 | None | Control link 250 ms late for 3 s |
| `phase9_stress` | 97 | 4 | 6 obstacles, gusts, noisy GPS |
| `edge_people_building` | 4050 | None | A building and 4 people; used for AI missions |
| `edge_people_building_north`, `edge_people_building_south` | 4050 | None | Same world; the drone starts facing north or south instead of east |

The wind scenarios use the `mixed_village` world: buildings, a wall and trees around a 5 m clear launch area. Source: [environment_presets.json](../../config/simulation/environment_presets.json).

`start-autonomy --profile edge-vision` works only with `edge_people_building`. For the other two, start the Drone API without a profile.

## How it works

- **The seed and sensor profile are fixed.** A command-line value that disagrees is refused. The seed repeats the random wind; computer timing still varies.
- **Faults start at set times.** Sensor delay and loss act on the public sensor streams, not on ArduPilot's own sensors.
- **`mavlink_fault_schedule`** breaks the link between the Drone API and ArduPilot. `loss` drops both directions; `delay` slows both. Simulation only.
- **The built-in mission is `takeoff_hover_land`.**
- **Success limits** (drift, tilt, speed) are in each file. `expected_outcome: reject` means the test passes when the run is refused.
- **Buildings** are simple boxes to collide with; roofs and windows are only visual. Trees have solid trunks and leaves.

Edit the JSON, not the generated files in `simulation/worlds/generated` and `simulation/models/phase5_*`.

## Build a world or score a route

```bash
/usr/bin/python3 scripts/simulation/build_phase5_world.py obstacle_course
/usr/bin/python3 scripts/simulation/score_phase5_trajectory.py \
  obstacle_course trajectory.json --route open
```
