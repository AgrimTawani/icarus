# Icarus architecture: the whole system on one page

Icarus is voice first. A person speaks a mission in plain words, such as "take off, find a building, fly around it and come
back". An AI model chooses each step from what it sees and measures. The software turns
that step into flight, then shows the model what happened.

**Simulation only.** Icarus flies in two simulators, Gazebo and AirSim. Nothing is approved for real flight.

## 1. The layers

Read from top to bottom. A command only moves down through every layer; measurements move back up.

![The layers from operator to motors](../assets/diagrams/layers.png)

*Solid grey: commands. Green: measurements. Dashed red: a stop or a refusal. Dashed grey: a reply. All diagrams use these colours.*

| Layer | In one sentence |
|---|---|
| **Operator** | Gives the mission, answers questions, can stop the drone at any time |
| **DCM** (Decision and Control Model) | Python loop that asks an AI model for one step, checks it, runs it, and reports back |
| **Drone API** | C++ program, `icarus-drone-api`, that is the only way to command the drone |
| **MAVLink gateway** | Part of the Drone API; speaks MAVLink, the drone message protocol |
| **ArduPilot** | Open flight-control software; keeps the drone stable and drives the motors |

Inside the Drone API: *guardrails* (reject unsafe requests), *mission executor* (runs one action at a time), *local
planner* (finds a path around obstacles), *safety supervisor* (watches all the time) and *state engine* (latest known
state).

## 2. One mission, step by step

"Take off, find a building, orbit it, return":

![One mission step by step](../assets/diagrams/one-mission.png)

A recorded run of this mission is in [DCM, section 11](DCM.md#11-a-real-example).

## 3. Who is allowed to do what

The rule is simple: **the closer to the motors, the more authority.**

| Who | May | May not |
|---|---|---|
| Operator | Start, stop, land, send home | Skip the guardrails through the DCM console |
| Decision model | Suggest one of 23 tools | Send any command directly |
| Camera model, YOLO | Report what is in an image | Suggest or send a flight command |
| DCM | Call the Drone API while it holds the control lease | Use MAVLink; override a rejection |
| Guardrails | Reject a request | Be turned off by the model |
| Safety supervisor | Abort an action; brake, return home, land | |
| ArduPilot | Control the motors | |
| Manual pilot | Meant to have priority | Not connected yet: Icarus gets no takeover signal, so it may set its own mode again. See [gaps](SAFETY.md#known-gaps) |

The **control lease** is a time-limited permission, renewed every 3 s. If the DCM dies while airborne, the lease expires.
The supervisor then brakes, and returns home after 5 more seconds. The reasons are in
[ADR-0001](ADR-0001-SAFETY-AUTHORITY.md).

Some limits, from [the safety policy](../../config/safety/v1.yaml): 30 m altitude, 100 m from home, 5 m/s, 2 m hard
obstacle distance, return home at 30 % battery, land at 20 %. See [Safety](SAFETY.md).

## 4. What runs where

![Which program runs each part, and how they connect](../assets/diagrams/processes.png)

SITL means "software in the loop": the real ArduPilot code, running on a computer instead of on a drone.

| From | To | How | Address |
|---|---|---|---|
| DCM | Drone API | gRPC (a remote-call protocol), no encryption | TCP `127.0.0.1:50051` |
| Drone API | ArduPilot | MAVLink | TCP `127.0.0.1:5760` |
| DCM | Local model | HTTP | `127.0.0.1`, a free port |
| DCM | Cloud model | HTTPS | `ICARUS_LLM_BASE_URL`, `ICARUS_VLM_BASE_URL` |
| ArduPilot | Gazebo | Simulated physics link | UDP `127.0.0.1:9002` |
| ArduPilot | Gazebo sensor bridge | MAVLink | UDP `127.0.0.1:14562` |
| Gazebo | Drone API and DCM | Gazebo topics, e.g. `/icarus/sensors/d435i/image` | Local only |
| ArduPilot | AirSim | Simulated physics link | UDP 9003 and 9002 |
| DCM and tools | AirSim | AirSim remote calls | TCP 41451 |
| AirSim sensor bridge | Drone API | LiDAR points | UDP `127.0.0.1:41452` |

Two terminals plus the simulator are needed. [Simulation](../simulation/README.md) has the details.

## 5. Design principles

1. **The model suggests; code decides.** A model's reply is never sent to the drone without checks.
2. **One step at a time.** Each step is chosen after seeing the last real result.
3. **Seeing is not measuring.** A camera answer can start a search. Flying to an object needs a LiDAR measurement.
4. **Unknown is not safe.** Missing or stale data is marked as such. It should never become zero, "no" or "clear". LiDAR has [gaps](SAFETY.md#known-gaps) here.
5. **One door.** Every command goes through the Drone API. Only its gateway sends flight commands to ArduPilot during a
   mission.
6. **Stopping beats everything.** Operator commands work even while the model is thinking.
7. **Record everything.** Each run keeps its prompts, replies, results and model identity.
8. **Local or cloud, same rules.** Where the model runs does not change any check.

## 6. What the system gives you back

Every run is saved as an **episode**: prompts, decisions, actions, state and outcome, with file fingerprints. It can be
replayed and scored. Operators are not identified, and episodes are marked as not reviewed for training. See
[Episodes and evaluation](EPISODES-AND-EVALUATION.md).

## 7. Where to read more

| Document | Read it to learn |
|---|---|
| [DCM](DCM.md) | How decisions are made, checked and stopped |
| [Models](MODELS.md) | Decision, camera and detector models; local and cloud |
| [Perception](PERCEPTION.md) | How images and LiDAR become measurements |
| [Drone API](DRONE-API.md) | The services, actions, guardrails and planner |
| [Safety](SAFETY.md) | Every limit and automatic reaction |
| [MAVLink gateway](MAVLINK-GATEWAY.md) | How commands reach the autopilot |
| [Flight control](FLIGHT-CONTROL.md) | ArduPilot modes, control loops and motors |
| [Episodes and evaluation](EPISODES-AND-EVALUATION.md) | What is recorded and how it is scored |
| [Simulation](../simulation/README.md) | Gazebo, AirSim, ports and data flow |
| [Research](../research/README.md) | Experiments and results |
| [Getting started](../guides/GETTING-STARTED.md) | First flight in a simulator |
| [Simulation operations](../guides/SIMULATION-OPERATIONS.md) | Running and stopping the simulators |
| [Model setup](../guides/MODEL-SETUP.md) | Setting up local or cloud models |
| [Mission guide](../guides/MISSION-GUIDE.md) | What missions you can give |
| [Development](../guides/DEVELOPMENT.md) | Building and testing |
| [Troubleshooting](../guides/TROUBLESHOOTING.md) | Fixing common problems |
| [Configuration](../reference/CONFIGURATION.md) | Every setting |
| [Tool catalogue](../reference/TOOL-CATALOGUE.md) | All 23 tools |
| [Glossary](../reference/GLOSSARY.md) | Words and abbreviations |
| [Repository map](../reference/REPOSITORY-MAP.md) | Where the code is |
| [Project status](../reference/PROJECT-STATUS.md) | What works and what does not |
| [Dependencies](../reference/DEPENDENCIES.md) | External software |
| [Roadmap](../ROADMAP.md) | What may come next |

Design records: [safety authority](ADR-0001-SAFETY-AUTHORITY.md),
[simulation and real parity](ADR-0002-SIMULATION-REAL-PARITY.md),
[reproducible scenarios](ADR-0003-REPRODUCIBLE-SCENARIOS.md).

## 8. Limits

- **No real flight.** The safety numbers are for simulation and say so in the policy file.
- **Cloud mode** has been tested end to end only against a local stand-in server.
- **The links are not encrypted** (gRPC and MAVLink), which is only acceptable because they stay on one computer.
- **One drone.** The vehicle id `icarus-01` is fixed in the client.
- **Mission success is the model's own report**, checked once against the results but not against the real world.
- **AirSim battery is fixed.** [The AirSim launcher](../../scripts/start-autonomy-airsim) sets it to 100 %, so low-battery
  reactions are not exercised there.
- **Landing-spot assessment** works in Gazebo only.
