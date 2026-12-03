# Repository map

Where everything is. "Not in Git" means it is made on your computer.

## Top level

| Path | Contents |
| --- | --- |
| `README.md` | Start page |
| `CMakeLists.txt` | C++ build |
| `.github/workflows/` | Automatic checks |
| `config/` | Settings. See [Configuration](CONFIGURATION.md) |
| `containers/` | Docker files |
| `cpp/` | C++ services |
| `perception/` | C++ LiDAR and obstacle map |
| `proto/icarus/v1/` | Messages between Python and C++ |
| `python/` | Python code |
| `requirements/` | Python packages |
| `scripts/` | Commands |
| `simulation/` | Worlds, drone models, plugins |
| `tests/` | Tests |
| `docs/` | Documents |

Not in Git: `.venv/`, `build/`, `logs/`, `output/`, `tmp/`, `third_party/`, `_reference/`.

## C++

| Path | Does |
| --- | --- |
| `cpp/drone_api/` | gRPC server, control leases, capabilities, `main.cpp` |
| `cpp/guardrails/` | Refuses unsafe commands. Also builds offline checking tools |
| `cpp/mission_executor/` | Runs actions |
| `cpp/local_planner/` | Finds paths around obstacles |
| `cpp/safety_supervisor/` | Watches flight, acts on danger |
| `cpp/state_engine/` | Latest drone state, battery checks |
| `cpp/mavlink_gateway/` | Talks to ArduPilot |
| `cpp/autonomy_core/` | Clock |
| `perception/lidar/` | Gazebo and AirSim LiDAR input |
| `perception/obstacle_map/` | Obstacle map |

Folders holding only `.gitkeep`, such as `perception/camera/`, are empty placeholders.

## Python

| Path | Does |
| --- | --- |
| `python/dcm/fly_cli.py` | `dcm-fly` program |
| `python/dcm/fly.py` | Agent loop |
| `python/dcm/agent_tools.py` | Tools and their checks |
| `python/dcm/skills.py` | Search and survey |
| `python/dcm/destinations.py` | Places, objects, waypoints |
| `python/dcm/actions.py` | Builds Drone API requests |
| `python/dcm/agent_context.py` | Prompt and drone state for the model |
| `python/dcm/llama_runtime.py` | Local model server |
| `python/dcm/operator_control.py`, `console.py` | Your commands |
| `python/model_runtime/` | Cloud model and local/cloud switch |
| `python/perception/` | YOLO, vision model, measuring objects, landing zone |
| `python/simulation/` | AirSim sensors (read only) |
| `python/dataset_tools/` | Episode record, replay, export |
| `python/dcm/evaluate*.py`, `compare*.py`, `observe*.py`, `promotion.py`, `v2_*.py` | Offline evaluation |

`python/evaluation/` is empty.

## Scripts

| Group | Commands |
| --- | --- |
| Install and check | `bootstrap`, `install_dependencies.sh`, `check-workspace`, `check-docs`, `generate-proto`, `build-metadata` |
| Models | `setup-model-runtime`, `setup-vlm-runtime`, `setup-edge-vision-runtime`, `setup-vision-runtime` |
| Gazebo | `start-sim`, `sim`, `start-autonomy`, `manual-control`, `view-camera`, `capture-camera-frame`, `capture-depth-frame` |
| AirSim | `start-airsim-realistic`, `start-airsim-stack`, `start-airsim`, `start-airsim-icarus7`, `start-autonomy-airsim`, `stop-airsim`, `view-airsim-camera`, `airsim-doctor`, `airsim-smoke`, `airsim-sensor-bridge`, `capture-airsim-frame`, `fetch-airsim-blocks`, `fetch-airvln-environments` |
| Custom AirSim drone | `install-airsim-icarus7-module`, `validate-airsim-icarus7-module`, `test-airsim-icarus7-airlib`, `package-airsim-icarus7-environment` |
| Fly | `dcm-fly`, `run-mission` |
| Live tests | `test-phase8`, `test-phase9`, `test-phase12-low-battery`, `test-phase12-narrow-route`, `fly-episode-corpus` |
| Live tests that fail ([why](PROJECT-STATUS.md#setup-and-tools)) | `test-phase12-dcm-timeout`, `run-golden-run` |
| Episodes | `replay-episode`, `test-phase10`, `export-candidates`, `evaluate-live-episodes`, `report-edge-vision` |
| Camera tools | `detect-edge-image`, `detect-image`, `assess-landing-zone`, `start-edge-vision` |
| Offline evaluation | `evaluate-dcm`, `observe-dcm`, `compare-dcm`, `build-dcm-feedback`, `evaluate-dcm-v2-promotion`, `check-phase12-gates`, `phase12-campaign`, `generate-dcm-body` |

Useful files in `scripts/autonomy/`:

| File | Does |
| --- | --- |
| `check_cloud_provider.py` | Checks a cloud service |
| `replay_decision_latency.py` | Replays recorded decisions on a model |
| `episode_latency.py` | Shows decision times |
| `evaluate_operator_missions.py`, `run_operator_acceptance.py` | Run many missions |
| `run_mission.py` | Drone API client that `dcm-fly` also uses |

## Simulation

| Path | Contents |
| --- | --- |
| `simulation/scenarios/` | Test settings |
| `simulation/models/` | Drone and object models. `phase5_*` is generated |
| `simulation/worlds/` | Worlds. `generated/` is generated |
| `simulation/plugins/` | Gazebo plugins |
| `simulation/parameters/` | ArduPilot parameters |
| `simulation/airsim/` | Custom AirSim drone source |
| `simulation/patches/` | Battery patch for the Gazebo plugin |

## Documents

| Path | Contents |
| --- | --- |
| `docs/README.md`, `docs/VISION.md`, `docs/ROADMAP.md` | Index, goal, what comes next |
| [`docs/guides/`](../guides/GETTING-STARTED.md) | How to do things |
| [`docs/architecture/`](../architecture/README.md) | How it works, part by part. Also [DESIGN-DECISIONS.md](../architecture/DESIGN-DECISIONS.md) and [RELEASE-GATES.md](../architecture/RELEASE-GATES.md) |
| [`docs/simulation/`](../simulation/README.md) | [GAZEBO.md](../simulation/GAZEBO.md), [AIRSIM.md](../simulation/AIRSIM.md), [COORDINATE-FRAMES.md](../simulation/COORDINATE-FRAMES.md) |
| [`docs/vehicle/AIRCRAFT.md`](../vehicle/AIRCRAFT.md) | The aircraft |
| [`docs/research/`](../research/README.md) | [EVALUATION.md](../research/EVALUATION.md), [RELATED-WORK.md](../research/RELATED-WORK.md), test data in `vision-bench/` |
| `docs/reference/` | Look-up tables and [project status](PROJECT-STATUS.md) |
| `docs/assets/` | Pictures and diagrams |
| `docs/startup/` | Business documents |

## Rules

- Never edit `third_party/` or generated files. Change the source or add a patch.
- Simulator details stay out of mission code.
- Large recordings stay out of Git.
