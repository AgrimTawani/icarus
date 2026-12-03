# Running the simulators

Icarus has two simulators. Run one at a time: they use the same network ports.

| | Gazebo | AirSim |
| --- | --- | --- |
| Best for | Repeatable tests, wind, faults | Realistic-looking city images |
| Start | `./scripts/start-sim` | `./scripts/start-airsim-realistic` |
| Drone API | `./scripts/start-autonomy` | `./scripts/start-autonomy-airsim` |
| Stop | Ctrl+C in its terminal | `./scripts/stop-airsim` |
| Autopilot | ArduPilot SITL | ArduPilot SITL |

SITL means "software in the loop": the real autopilot program runs on your computer. The design is described in
[Simulation overview](../simulation/README.md).

**Plug the laptop in first.** On battery, flights fail for reasons that have nothing to do with the code.

Start each one only after the one before it is ready:

1. **Terminal 1:** the simulator.
2. **Terminal 2:** the Drone API.
3. **Terminal 3:** `dcm-fly` or `run-mission`.

You can open the camera viewer once terminal 1 is ready. To fly by hand, use `manual-control` instead of terminals 2 and 3.

Only one program may control the drone. Use `dcm-fly`, `run-mission` **or** `manual-control`.

## Gazebo

### Terminal 1: simulator

```bash
./scripts/start-sim --profile edge-vision --gui
```

It starts the world, the drone, ArduPilot and the sensors. It never arms or flies. Wait for `SIMULATOR READY`.
Leave out `--gui` to run without a window.

| Profile | World |
| --- | --- |
| `edge-vision` | People and a building, no wind. Use this for AI missions. |
| `simulation-empty` | Empty, no wind |
| `simulation-wind` | Village, light wind |
| `simulation-obstacles` | Buildings, walls and trees |
| `simulation-adverse` | Wind, sensor faults and a low battery together |
| `simulation-perception-stress` | Obstacles and strong wind, for the obstacle test |
| `hardware-bench`, `hardware-flight` | Reserved names. They do not work. |

`--list-profiles` prints this list. `--scenario NAME` picks any file in
[`simulation/scenarios`](../../simulation/scenarios/README.md) directly.

Other options: `--video-destination IPV4` (who receives the camera video, default this computer), `--video-port`
(default 5600), `--navigation-ready-timeout` (default 120 s), `--seed`, `--preflight-only`.

### Terminal 2: Drone API

```bash
./scripts/start-autonomy --profile edge-vision
```

Add `--profile edge-vision` only for that world; otherwise run it with no arguments. It builds the C++ code, then
prints `ICARUS_DRONE_API_READY`. It stops by itself if the simulator stops.

### Terminal 3: mission

```bash
./scripts/dcm-fly                 # cloud model (needs ICARUS_LLM_* variables)
./scripts/dcm-fly --runtime local # local model, no internet
```

A fixed test flight that uses no AI:

```bash
./scripts/run-mission --mission takeoff_hover_land --altitude 3 --hover-seconds 10
./scripts/run-mission --mission preflight
```

### Stop

Type `/quit` in terminal 3. Then Ctrl+C in terminal 2, then terminal 1.

### One-command check

```bash
./scripts/sim --profile simulation-empty
```

This starts the simulator, flies one short test and exits.

## AirSim

AirSim is the second simulator. It shows detailed Unreal Engine cities. Flight still goes through the Drone API
and ArduPilot. AirSim's own movement commands are never used.

### Install a world

| Command | Gets | Size |
| --- | --- | --- |
| `./scripts/fetch-airsim-blocks` | Simple "Blocks" world | Small |
| `./scripts/fetch-airvln-environments` | 25 city scenes | About 35 GB download, 41 GB unpacked |

The cities are licensed CC BY-NC 4.0: **non-commercial research only**. Do not redistribute them.

### Run

```bash
# Terminal 1: returns when ready. Scene 6 is the default. --gui opens a window.
./scripts/start-airsim-realistic --scene 6

# Terminal 2
./scripts/start-autonomy-airsim

# Terminal 3
./scripts/dcm-fly --runtime local
```

Wait for `AirSim + ArduPilot stack is ready` before terminal 2. The stack keeps running in the background after
terminal 1 returns.

For the Blocks world, replace terminal 1 with:

```bash
./scripts/start-airsim-stack --binary third_party/airsim/blocks-v1.8.0-linux/Blocks/LinuxNoEditor/Blocks.sh
```

### Stop

```bash
./scripts/stop-airsim
```

Checks: `./scripts/airsim-doctor` (settings only, starts nothing) and `./scripts/airsim-smoke` (reads sensors,
never moves the drone).

`./scripts/start-airsim-icarus7` is for a custom drone model. It needs a specially built Unreal world that has
**not** been produced yet. See [its readiness page](../simulation/AIRSIM-ICARUS7-READINESS.md).

## Cameras

| Simulator | Command | Shows |
| --- | --- | --- |
| Gazebo | `./scripts/view-camera` | Forward and downward colour video |
| AirSim | `./scripts/view-airsim-camera` | Forward colour and depth. `q` closes it. |

Viewers only watch. Closing one never affects the flight.

Gazebo video goes to UDP ports 5600 (forward) and 5601 (downward). To watch on another computer, start the simulator with
`--video-destination` set to that computer's address, and open both ports there.

## Manual control (Gazebo only)

```bash
./scripts/manual-control
```

With an Xbox controller it needs no window. For the keyboard, add `--hud`. `--list-controllers` shows what is connected.
It refuses to connect to anything but the simulator on this computer.

| Action | Keyboard | Xbox |
| --- | --- | --- |
| Roll / pitch | A, D / W, S | Right stick |
| Turn / throttle | Q, E / Up, Down | Left stick |
| Arm | Enter | A |
| Take off to 3 m | T | Y |
| Hold position (LOITER mode) | H or 3 | Start, or LB + D-pad up |
| Land | L | B |
| Return to launch | R | X |
| Disarm (on ground) | Backspace | Back |
| Stabilize mode | 1 | LB + D-pad left |
| Altitude-hold mode | 2 | LB + D-pad down |
| Acro mode | 4 | LB + D-pad right |
| Exit | Esc | |

On the Xbox stick, centre means **zero** throttle. Acro mode has no self-levelling. If you exit while flying, the
program asks the drone to land.

## Fault tests

Each test needs a fresh simulator and Drone API running in other terminals.

| Test | Start the simulator with | Then run |
| --- | --- | --- |
| Fixed flights and rejected commands | `./scripts/start-sim --profile simulation-empty` | `./scripts/test-phase8` |
| Wind, obstacles, LiDAR dropout | `./scripts/start-sim --profile simulation-perception-stress` | `./scripts/test-phase9` |
| Refuse to arm on a low battery | `./scripts/start-sim --scenario adverse_combined` | `./scripts/test-phase12-low-battery` |
| Fly around a wall | `./scripts/start-sim --scenario obstacle_course` | `./scripts/test-phase12-narrow-route` |
| Lose the autopilot link | `./scripts/start-sim --scenario mavlink_loss` | Any mission: the link drops for 3 s, 15 s after the API starts |
| Slow autopilot link | `./scripts/start-sim --scenario mavlink_delay` | Any mission: 250 ms delay for 3 s |
| Refuse too much wind | `./scripts/sim --scenario wind_limit_reject` | Nothing: it must refuse to start |

(LiDAR is a laser distance sensor. MAVLink is the message format ArduPilot uses.)

Autopilot sensor loss, in `edge-vision`, **without** the Drone API:

```bash
third_party/ardupilot/.venv/bin/python scripts/simulation/test_autopilot_sensors.py --fly --faults --proximity-stop
```

Two old tests no longer work with the current mission loop:

| Script | Problem |
| --- | --- |
| `test-phase12-dcm-timeout` | Reads a result field (`counts`) that no longer exists. |
| `run-golden-run` | Uses `dcm-fly --runtime scripted`, which no longer exists. |

## Ports

| Port | Used by |
| --- | --- |
| TCP 5760 | ArduPilot MAVLink |
| UDP 9002 | Flight data between simulator and ArduPilot |
| UDP 9003 | AirSim to ArduPilot sensor data |
| UDP 14562 | Must be free for Gazebo to start |
| TCP 50051 | Drone API |
| UDP 5600, 5601 | Gazebo camera video |
| TCP 41451 | AirSim remote control interface |
| UDP 41452 | AirSim LiDAR data |

## Records

Each session with the Drone API writes `logs/episodes/<id>/`. Simulator logs are in `logs/simulation/`. Useful commands:

```bash
./scripts/replay-episode --complete logs/episodes/<id>
.venv/bin/python scripts/autonomy/episode_latency.py logs/episodes/<id>
```

The first checks that the record is intact. The second lists how long each model decision took. More in
[Episodes and evaluation](../architecture/EPISODES-AND-EVALUATION.md).
