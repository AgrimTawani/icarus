# Icarus

**Fly a drone by telling it what to do, with safety checks the AI cannot skip.**

![CI](https://github.com/AgrimTawani/icarus/actions/workflows/ci.yml/badge.svg)
![Status: simulation only](https://img.shields.io/badge/status-simulation%20only-blue)
![AI: local or cloud](https://img.shields.io/badge/AI-local%20or%20cloud-5a4fcf)
![Flight control: ArduPilot](https://img.shields.io/badge/flight%20control-ArduPilot-2d7d46)
![Simulators: Gazebo and AirSim](https://img.shields.io/badge/simulators-Gazebo%20%7C%20AirSim-b35900)

You type a mission in everyday words. An AI model picks one step at a time. Ordinary code checks each step before the drone moves, and can refuse it.

<p align="center">
  <img src="docs/assets/media/airsim-house-orbit.gif" alt="Forward camera view from a simulated drone circling a house" width="640" />
  <br>
  <em>AirSim: the drone's camera while it circles a house. Sped up about 12 times. This was the second try, after a safety check stopped the first.</em>
</p>

> **Simulation only.** Icarus has never flown a real drone and is not approved to.

## Contents

[What it does](#what-it-does) · [How it works](#how-it-works) · [The main parts](#the-main-parts) · [Local and cloud AI](#local-and-cloud-ai) · [Safety](#safety) · [See it fly](#see-it-fly) · [Quick start](#quick-start) · [Status](#status) · [Research](#research) · [Documentation](#documentation)

## What it does

Give Icarus a mission like this:

> *"Go up to about 5 meters, look around until you find a building, fly around it once keeping the camera pointed at it, and come back and land."*

It can:

- **Fly:** take off, move, turn, hold, follow a route, return home and land.
- **Look:** search for an object, answer questions about the view, and count objects.
- **Measure:** find how far away an object is with LiDAR, a laser distance sensor.
- **Act on what it finds:** approach, circle or fly over the measured object.
- **Ask:** stop and ask you when the mission is unclear.
- **Report honestly:** check a claim of success against what the tools really returned.

## How it works

```mermaid
flowchart TB
    U["You<br/>type a mission"] --> D["DCM<br/>picks and checks one step"]
    D <--> AI["AI models<br/>local or cloud"]
    D -->|"one typed request"| A["Drone API<br/>safety checks and path planning"]
    A -->|"approved command"| G["MAVLink gateway<br/>translates for the autopilot"]
    G --> P["ArduPilot<br/>keeps the drone stable"]
    P --> M["Motors<br/>simulated"]
    M --> S["Sensors<br/>simulated"]
    S -->|"position, LiDAR"| A
    S -->|"camera"| D
```

Each step is one loop:

1. **Read** the drone's current state.
2. **Ask** the AI model for one action.
3. **Check** that the action is valid.
4. **Run** it through the Drone API.
5. **Tell** the model what really happened, then repeat.

Three rules shape the design:

| Rule | Why |
| --- | --- |
| **The AI suggests; code decides.** | A wrong answer should be refused before it reaches the motors. |
| **Seeing is not measuring.** | The AI may say "I see a house", but the drone approaches, circles or flies over that house only after LiDAR has measured it. It may turn or take short, checked steps to get a measurement. |
| **One step at a time.** | The next choice uses what just happened, not a guess made before takeoff. |

[Read the full architecture →](docs/architecture/README.md)

## The main parts

| Part | What it does | Learn more |
| --- | --- | --- |
| **DCM** (Decision and Control Model) | Runs the mission: gathers state, asks the AI for a step, checks it and records the result | [DCM](docs/architecture/DCM.md) |
| **AI models** | One picks actions. One answers questions about camera images. A detector counts common objects. | [Models](docs/architecture/MODELS.md) |
| **Perception** | Turns "I see it" into a measured position | [Perception](docs/architecture/PERCEPTION.md) |
| **Drone API** | The single door to the drone. It checks, plans, runs and cancels every action. | [Drone API](docs/architecture/DRONE-API.md) |
| **MAVLink gateway** | Turns approved actions into MAVLink, the message language drones use | [MAVLink gateway](docs/architecture/MAVLINK-GATEWAY.md) |
| **Final drone controls** | ArduPilot turns targets into motor speeds, many times a second | [Flight control](docs/architecture/FLIGHT-CONTROL.md) |
| **Safety supervisor** | Watches whenever the motors are armed, and can brake, return home or land | [Safety](docs/architecture/SAFETY.md) |
| **Episodes** | Saves each mission so it can be checked later | [Episodes](docs/architecture/EPISODES-AND-EVALUATION.md) |

### From words to motors

```mermaid
sequenceDiagram
    actor You
    participant DCM
    participant AI as AI model
    participant API as Drone API
    participant GW as MAVLink gateway
    participant AP as ArduPilot
    You->>DCM: "Circle the building"
    DCM->>AI: mission, state, list of tools
    AI-->>DCM: orbit(building, 5 m)
    DCM->>DCM: check the request, measure the building
    DCM->>API: Orbit request
    API->>API: safety checks
    API->>GW: flight targets
    GW->>AP: MAVLink commands
    AP->>AP: drive the motors
    AP-->>API: position and status
    API-->>DCM: result with measured error
    DCM->>AI: what really happened
```

## Local and cloud AI

**Icarus supports both.** Pick one with a single flag. The tools and safety checks stay the same.

| | Local | Cloud |
| --- | --- | --- |
| **Flag** | `--runtime local` | `--runtime cloud` (default) |
| **Where the AI runs** | On your computer, with llama.cpp | On any service with a chat-completions HTTP API |
| **Internet needed** | No | Yes |
| **Graphics card for the AI** | Tested with 6 GB of graphics memory | Not needed for the cloud models |
| **Local model files** | Needed | Some are still needed for the camera tools; there is no cloud-only install yet |
| **Where images go** | Stay on your computer | Sent to the service you choose |
| **If the AI is slow or fails** | Mission stops; Icarus asks the drone to hold | Short retries, then the same |
| **Tested so far** | Gazebo and AirSim missions | One Gazebo mission, using a local stand-in server |

Object detection with YOLO always runs on your computer.

> **Not tested yet:** a real hosted service.

[Set up a model →](docs/guides/MODEL-SETUP.md) · [How models are used →](docs/architecture/MODELS.md)

## Safety

```mermaid
flowchart LR
    R["AI request"] --> V["Is it a valid tool call?"] --> L["Is this client in control?"] --> G["Is it within limits?"] --> C["Is the path clear?<br/>(most moves, rechecked in flight)"] --> F["Fly"]
    V -.->|"no"| X["Refused"]
    L -.->|"no"| X
    G -.->|"no"| X
    C -.->|"no"| X
    W["Safety supervisor"] -.->|"can brake, return home or land"| F
```

Takeoff, landing and return home have no path check. Stored routes and latitude/longitude targets are watched in flight but not planned around obstacles.

The AI cannot drive motors, send raw MAVLink or run commands on your computer.

These checks have known gaps, listed on the [safety page](docs/architecture/SAFETY.md). Read it before relying on any of them.

## See it fly

<table>
<tr>
<td width="50%"><img src="docs/assets/media/gazebo-building-orbit.gif" alt="Forward camera view circling a test building in Gazebo" /><br><em>Gazebo: circling a test building, sped up about 12 times.</em></td>
<td width="50%"><img src="docs/assets/media/gazebo-people-building.jpg" alt="Test building with three people in front of it in Gazebo" /><br><em>Gazebo: the building-and-people test world.</em></td>
</tr>
</table>

**Searching.** The drone turns about 30° at a time and asks the camera model if it sees the object. It stops at the first yes.

<p align="center"><img src="docs/assets/media/search-sequence.jpg" alt="Seven AirSim camera views as the drone turns, ending when a house is seen" width="900" /><br><em>AirSim: seven looks, ending when the camera model answers yes.</em></p>

**Flying the result.** This flight found a building, circled it, came home and landed.

<p align="center"><img src="docs/assets/media/flight-path.png" alt="Top-down track and altitude plot of one Gazebo mission with each tool call marked" width="900" /><br><em>Gazebo: one recorded flight, using the autopilot's own position estimate.</em></p>

Image sources and credits are in the [media notes](docs/assets/media/README.md). The AirSim city images use a CC BY-NC 4.0 asset pack, so they are for non-commercial use only.

## Quick start

You need Ubuntu 24.04. First follow [Getting started](docs/guides/GETTING-STARTED.md) once. The setup order matters: the model tools must be in place before the simulator setup can finish.

Then use three terminals.

**Terminal 1: start the simulator**

```bash
./scripts/start-sim --profile edge-vision --server-only
```

**Terminal 2: start the Drone API**, once terminal 1 says it is ready

```bash
./scripts/start-autonomy --profile edge-vision
```

**Terminal 3: fly**, once terminal 2 prints `ICARUS_DRONE_API_READY`

With a local model:

```bash
./scripts/dcm-fly --runtime local --profile edge-vision --mission "Take off to 3 meters, wait 2 seconds, then land."
```

With a cloud model:

```bash
export ICARUS_LLM_BASE_URL=https://api.example.com/v1
export ICARUS_LLM_API_KEY=your-key
export ICARUS_LLM_MODEL=your-model
.venv/bin/python scripts/autonomy/check_cloud_provider.py
./scripts/dcm-fly --profile edge-vision --mission "Take off to 3 meters, wait 2 seconds, then land."
```

Never save a key in a file that gets committed.

[Full setup guide →](docs/guides/GETTING-STARTED.md) · [What you can ask it to do →](docs/guides/MISSION-GUIDE.md) · [If something breaks →](docs/guides/TROUBLESHOOTING.md)

## Status

| Area | State |
| --- | --- |
| Gazebo missions | Working |
| AirSim city missions | Working, with a generic drone; some missions stop for safety |
| Local AI | Working |
| Cloud AI | Built; a real hosted service is not tested |
| Custom Icarus7 drone in AirSim | Holds height in a test world; no AI mission flown |
| Real drone | Not started |

[Detailed status →](docs/reference/PROJECT-STATUS.md) · [Roadmap →](docs/ROADMAP.md)

## Research

| Question | What we found |
| --- | --- |
| Why were decisions slow? | The model reread its long tool list each time. Reusing it cut the typical decision from 14.9 s to about 2 s. |
| Does faster AI make missions much faster? | No. In one set of 13 flights, decisions took 7% of the time. Most of the rest was flying. |
| Can a small AI model be trusted alone? | No. Tiny changes in its input can change its choice, so code checks every step. |

Most missions were flown once, so treat these as examples, not success rates. [Read the research →](docs/research/README.md)

## Documentation

| I want to… | Start here |
| --- | --- |
| Understand the system | [Architecture](docs/architecture/README.md) |
| Run it | [Getting started](docs/guides/GETTING-STARTED.md) |
| Give it missions | [Mission guide](docs/guides/MISSION-GUIDE.md) |
| Change the code | [Development](docs/guides/DEVELOPMENT.md) |
| Look up a word | [Glossary](docs/reference/GLOSSARY.md) |
| Browse everything | [Documentation index](docs/README.md) |

## Project layout

```text
cpp/          Drone API, safety and MAVLink gateway (C++)
python/       DCM, AI models, camera code and recording
proto/        Message formats between Python and C++
perception/   LiDAR and obstacle code
simulation/   Drone models, worlds and plugins
config/       Limits, prompts and settings
scripts/      Commands you run
tests/        Automated tests
docs/         Documentation
```

## Licence and credits

There is no licence file yet, so no reuse rights are granted. This is tracked in [issue #1](https://github.com/AgrimTawani/icarus/issues/1). Third-party parts have their own terms, including the AGPL-3.0 Ultralytics detector; see [third-party software](docs/reference/THIRD-PARTY.md).

Icarus builds on ArduPilot, Gazebo, AirSim, llama.cpp, Qwen and Ultralytics YOLO. Some early design ideas came from the AerialClaw project.
