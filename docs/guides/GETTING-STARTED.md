# Getting started

Go from a fresh computer to your first simulated mission. You set up three parts:

| Part | What it is |
| --- | --- |
| Simulator | Gazebo draws the world and its physics. ArduPilot SITL ("software in the loop") is the real autopilot program, running on your computer |
| Drone API | A C++ service. Every flight command passes through it on the way to ArduPilot |
| DCM | The Decision and Control Model: the agent loop. It takes your mission, asks an AI model for one step at a time, and runs that step |

![How the parts connect](../assets/diagrams/system.png)

## 1. Check your computer

| Need | Why |
| --- | --- |
| Ubuntu 24.04, x86_64 | The installer refuses anything else. |
| 16 GB RAM | The size of the test computer. |
| NVIDIA graphics card, about 6 GB | Runs the local model. The tested card is an RTX 4050 Laptop GPU. |
| 30 GB free disk (about 75 GB more for AirSim cities) | Source code, builds, models. |
| Mains power | On battery the laptop slows down and flights abort. |
| `sudo` access and internet | To install. Local missions then need no network. |

Install the local model even if you plan to fly with a cloud model. Step 3 needs an NVIDIA driver, and step 4 checks the
local model files.

## 2. Install the Python and C++ tools

```bash
git clone https://github.com/AgrimTawani/icarus.git
cd icarus
./scripts/bootstrap --profile ml
```

[`bootstrap`](../../scripts/bootstrap) has four profiles:

| Profile | Installs |
| --- | --- |
| `dev` | Compilers, Python environment, lint and test tools. |
| `ml` | `dev` plus the AI packages and YOLO. |
| `simulation` (default) | `dev` plus ArduPilot SITL and Gazebo. |
| `all` | Everything above. |

`--skip-system` skips the `apt` step. Expected last line: `Icarus ml bootstrap completed`.

**Order matters.** Run `ml`, then step 3, then `simulation`. The final check of the `simulation` profile also
looks for the llama.cpp source, which step 3 downloads.

## 3. Install the local AI model

This builds llama.cpp (the program that runs the model) and downloads the model the default settings expect.
It uses `sudo` and may install about 3 GB of CUDA tools.

```bash
HF_REPO=bartowski/Qwen_Qwen3.5-4B-GGUF \
MODEL_REVISION=ba06320255db2dbec194dad738d066be90dabf29 \
MODEL_FAMILY=qwen3.5 \
PRIMARY=Qwen_Qwen3.5-4B-Q4_K_M.gguf PRIMARY_QUANT=q4_k_m \
SECONDARY=Qwen_Qwen3.5-4B-Q4_K_M.gguf SECONDARY_QUANT=q4_k_m \
./scripts/setup-model-runtime

.venv/bin/hf download bartowski/Qwen_Qwen3.5-4B-GGUF mmproj-Qwen_Qwen3.5-4B-f16.gguf \
  --revision ba06320255db2dbec194dad738d066be90dabf29 --local-dir ~/models/qwen
```

Keep those variables. Without them the script downloads a model that does not match the default settings.

The default settings contain `/home/agrim`. Make a copy with your own paths:

```bash
sed "s#/home/agrim#$HOME#g" config/dcm/agent-runtime.json > ~/models/agent-runtime.json
```

Details: [Model setup](MODEL-SETUP.md).

## 4. Install the simulator and camera models

```bash
./scripts/bootstrap --profile simulation
FLIGHT_MANIFEST=~/models/agent-runtime.json ./scripts/setup-edge-vision-runtime
```

The second command needs Gazebo, so keep this order. It downloads the YOLO detector, the moving-person models used in
the `edge-vision` world, and a second vision model. It writes `~/models/edge/MANIFEST.json`.

Check everything without flying:

```bash
./scripts/check-workspace --scope simulation
./scripts/start-sim --list-profiles
```

The first command runs the tests and builds. It ends with `Icarus simulation workspace validation passed`.

## 5. Fly your first mission

Open three terminals in the repository.

**Terminal 1: simulator.** Wait for `SIMULATOR READY`. Add `--gui` to see the world.

```bash
./scripts/start-sim --profile edge-vision
```

**Terminal 2: Drone API.** Wait for `ICARUS_DRONE_API_READY`. The first run compiles the code.

```bash
./scripts/start-autonomy --profile edge-vision
```

**Terminal 3: mission.** The local model needs no internet.

```bash
./scripts/dcm-fly --runtime local --manifest ~/models/agent-runtime.json
```

Give your mission at `mission>`. Speech input is the next build, so today it goes in as text:

```text
Go up 3 m, face east, wait 5 seconds, then land.
```

You see one line starting with `→` for each step, such as `→ takeoff {...}`, and then a summary with the
outcome. The outcome is `completed` only if the model reported every step as done.

To fly with a cloud model instead, set three variables and drop `--runtime local`
(see [Model setup](MODEL-SETUP.md)).

## 6. Stop

1. Enter `/quit` in terminal 3. If the drone is flying, it returns home and lands first.
2. Press Ctrl+C in terminal 2, then terminal 1.

Let each launcher clean up what it started. Do not kill single processes by hand.

## What gets created

| Path | Contents |
| --- | --- |
| `.venv/` | Python packages |
| `third_party/` | ArduPilot, Gazebo plugin, llama.cpp |
| `build/` | Compiled code |
| `~/models/` | Model files and their lists |
| `logs/episodes/` | One folder per flight: the full record |
| `logs/simulation/` | Simulator logs and the active session file |

The folders inside the repository are ignored by Git.

Next: [Mission guide](MISSION-GUIDE.md), [Running the simulators](SIMULATION-OPERATIONS.md),
[Troubleshooting](TROUBLESHOOTING.md). Limits: [Project status](../reference/PROJECT-STATUS.md#limits).
