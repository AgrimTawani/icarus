<h1 align="center">Icarus</h1>

<p align="center"><strong>The voice-first agentic harness for drones.</strong></p>

<p align="center">
  <img src="https://github.com/AgrimTawani/icarus/actions/workflows/ci.yml/badge.svg" alt="CI" />
  <img src="https://img.shields.io/badge/input-voice%20first-0f766e" alt="Input: voice first" />
  <img src="https://img.shields.io/badge/AI-local%20or%20cloud-5a4fcf" alt="AI: local or cloud" />
  <img src="https://img.shields.io/badge/flight%20control-ArduPilot-2d7d46" alt="Flight control: ArduPilot" />
  <img src="https://img.shields.io/badge/simulators-Gazebo%20%7C%20AirSim-b35900" alt="Simulators: Gazebo and AirSim" />
  <img src="https://img.shields.io/badge/status-simulation%20only-blue" alt="Status: simulation only" />
</p>

<p align="center">Say the mission. An AI agent flies it.<br />Icarus gives an AI model the eyes, tools and controls to fly a drone.</p>

<p align="center">
  <img src="docs/assets/media/airsim-house-orbit.gif" alt="Forward camera view from a simulated drone circling a house" width="640" />
  <br>
  <em>AirSim: the drone's camera while it circles a house. Sped up about 12 times.</em>
</p>

> Flying today in Gazebo and AirSim simulation. See [status](docs/reference/PROJECT-STATUS.md).

## Contents

[Why Icarus](#why-icarus) · [What you can say](#what-you-can-say) · [The harness](#the-harness) · [Local and cloud AI](#local-and-cloud-ai) · [See it fly](#see-it-fly) · [Results](#results) · [Quick start](#quick-start) · [Status](#status) · [Documentation](#documentation)

## Why Icarus

Flying a drone today takes a trained pilot, a flight plan or a fixed script. All three struggle when the situation changes.

AI models can reason, but they can't fly. They have no senses, no controls, and no way to tell whether a step worked.

**Icarus is the missing layer.** It turns a spoken order into a mission, and an AI model into a pilot.

## What you can say

> *"Go up to about 5 meters, look around until you find a building, fly around it once keeping the camera pointed at it, and come back and land."*

> *"Fly up to 30 meters and count how many houses there are in the 60 by 60 meter area in front of you, then land back home."*

Icarus has flown both in simulation. You name the goal. The agent picks the steps.

## The harness

A harness is everything around an AI model that lets it do a real job. The model is a part you can swap. The harness is the product.

![The Icarus harness: your voice goes in, an agent loop uses tools to see, measure and act, and the drone flies](docs/assets/diagrams/harness.png)

| What it does | How |
| --- | --- |
| **Turns speech into a mission** | One sentence sets the goal. The agent works out the steps. |
| **Decides in flight** | The agent picks one action, sees the result, then picks the next. |
| **Sees, then measures** | A vision model finds the object. LiDAR, a laser sensor, measures where it is. The drone flies to the measurement. |
| **Packs skill into one action** | "Search", "survey" and "orbit" are single actions, so a small model can fly a long mission. |
| **Recovers** | When a step fails, the agent gets the reason and can try another way. |
| **Reports what happened** | A claim of success is checked against what each action returned. |
| **Keeps the evidence** | Each mission is recorded, so you can replay it and compare models. |

### From voice to motors

![Twelve steps from a spoken mission to the motors and back](docs/assets/diagrams/words-to-motors.png)

| Part | Job | Read more |
| --- | --- | --- |
| **DCM** (Decision and Control Model) | Runs the agent loop | [DCM](docs/architecture/DCM.md) |
| **AI models** | Choose actions and answer questions about images | [Models](docs/architecture/MODELS.md) |
| **Perception** | Turns pixels into measured targets | [Perception](docs/architecture/PERCEPTION.md) |
| **Drone API** | Plans, checks and runs each action | [Drone API](docs/architecture/DRONE-API.md) |
| **MAVLink gateway** | Speaks the drone's language | [MAVLink gateway](docs/architecture/MAVLINK-GATEWAY.md) |
| **Final drone controls** | ArduPilot turns targets into motor speeds | [Flight control](docs/architecture/FLIGHT-CONTROL.md) |
| **Safety** | Rules that run under every action | [Safety](docs/architecture/SAFETY.md) |
| **Episodes** | Record, replay and score missions | [Episodes](docs/architecture/EPISODES-AND-EVALUATION.md) |

[Read the full architecture →](docs/architecture/README.md)

## Local and cloud AI

**Swap the brain with one flag.** Run on your own machine with no network, or use a larger model in the cloud. The rest of the harness stays the same.

| | Local | Cloud |
| --- | --- | --- |
| **Flag** | `--runtime local` | `--runtime cloud` (default) |
| **Runs on** | Your computer, with llama.cpp | Any service with a chat-completions API |
| **Network** | Not needed | Needed |
| **Images** | Stay on your computer | Go to the service you choose |
| **Graphics memory** | Tested with 6 GB | None for the cloud model |

YOLO object detection always runs locally. What has been tested with each is on the [status page](docs/reference/PROJECT-STATUS.md).

[Set up a model →](docs/guides/MODEL-SETUP.md) · [How models are used →](docs/architecture/MODELS.md)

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

## Results

Measured in simulation on one laptop with a 6 GB graphics card.

| What | Result |
| --- | --- |
| Typical time to choose an action | 14.9 s cut to about 2 s |
| Final Gazebo mission set | 5 of 5 completed |
| AirSim: find a house and orbit it | 3 of 3 completed |
| Building orbit in the recorded flight | Full circle, at most 0.12 m off its path |

These are small samples. [Methods and all results, including failures →](docs/research/README.md)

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
| Agent loop and tools | Working |
| Gazebo and AirSim missions | Working |
| Local AI | Working |
| Cloud AI | Working with a stand-in server; hosted service test is next |
| Speech-to-text | Next; missions go in as text today |
| Real aircraft | Not started |

[Detailed status →](docs/reference/PROJECT-STATUS.md) · [Roadmap →](docs/ROADMAP.md)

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

Icarus builds on ArduPilot, Gazebo, AirSim, llama.cpp, Qwen and Ultralytics YOLO. It includes MIT-licensed sensor code from AerialClaw.
