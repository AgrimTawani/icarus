# Configuration

Every setting you can change, in one place. Limits that protect the drone are in `config/safety/v1.yaml`.
An AI model cannot change any of these files.

## Files

### Safety and behaviour

| File | Sets |
| --- | --- |
| [`config/safety/v1.yaml`](../../config/safety/v1.yaml) | Safety limits and what to do on failure. Read by the Drone API |
| [`config/dcm/default_policy.json`](../../config/dcm/default_policy.json) | Numbers used when you leave them out |
| [`config/dcm/agent-runtime.json`](../../config/dcm/agent-runtime.json) | Local model files and cloud limits. See [Model setup](../guides/MODEL-SETUP.md) |
| [`config/dcm/prompts/system.md`](../../config/dcm/prompts/system.md) | Instructions the model gets |
| [`config/perception/target_localization.json`](../../config/perception/target_localization.json) | Camera and LiDAR numbers used to measure objects |
| [`config/perception/landing_zone.json`](../../config/perception/landing_zone.json) | Simulated landing depth sensor |

### Older evaluation files

Kept for offline tests of earlier designs. A `dcm-fly` mission does not follow them.

| File | Sets |
| --- | --- |
| `config/dcm/runtime.yaml` | Old failure rules |
| `config/dcm/v2-scorecard.yaml` | Old scoring thresholds |
| `config/dcm/vague_terms.json` | Old word list |
| `config/dcm/macros/`, `macro_scenarios/`, `profiles/` | Old mission templates and profiles |
| `config/dcm/schema/` | Record formats. The decision-trace one is still used by episode recording |
| `config/evaluation/dcm-v1-held-out.json` | Old test set |

### Simulation

| File | Sets |
| --- | --- |
| [`launch_profiles.json`](../../config/simulation/launch_profiles.json) | Names for `start-sim --profile` |
| [`simulation/scenarios/*.json`](../../simulation/scenarios/README.md) | World, wind, faults, battery, random seed |
| [`atmosphere.json`](../../config/simulation/atmosphere.json) | Turbulence |
| [`environment_presets.json`](../../config/simulation/environment_presets.json) | Buildings and trees |
| [`sensor_profiles.json`](../../config/simulation/sensor_profiles.json) | Sensor noise and battery |
| [`vehicle_components.json`](../../config/simulation/vehicle_components.json) | Weight and position of each part |
| `config/simulation/airsim/settings.*.json` | AirSim vehicle, cameras, ports |
| `config/simulation/airsim/*.parm` | AirSim ArduPilot parameters |
| `config/simulation/airsim/airvln-simulators.json`, `blocks-v1.8.0.json` | Where AirSim worlds come from |
| `config/simulation/airsim/airvln-env-6-reference.json` | Reference points in city scene 6 |
| `simulation/parameters/*.parm` | Gazebo ArduPilot parameters |

### Dependencies

| File | Sets |
| --- | --- |
| `config/dependencies/third_party.lock.json` | Exact versions of ArduPilot, its Gazebo plugin and llama.cpp |
| `config/dependencies/platform.json` | Supported system |
| `config/dependencies/patches/` | llama.cpp fix |
| `requirements/*.txt` | Python packages. See [Dependencies](DEPENDENCIES.md) |

`config/missions/` and `config/pixhawk/` are empty.

## Safety values

All from `config/safety/v1.yaml`. `rtl` means return to launch.

| Setting | Value |
| --- | --- |
| `geofence.max_altitude_m` | 30 |
| `geofence.max_distance_from_home_m` | 100 |
| `geofence.action_on_breach` | `rtl` |
| `motion.max_horizontal_speed_m_s` | 5 |
| `motion.max_climb_speed_m_s` / `max_descent_speed_m_s` | 2.5 / 1.5 |
| `motion.max_tilt_deg` | 30 |
| `motion.braking_deceleration_mps2` / `braking_reaction_s` | 1.0 / 1.5 |
| `battery.minimum_takeoff_percent` / `rtl_percent` / `land_percent` | 50 / 30 / 20 |
| `state_health.max_state_age_ms` | 500 |
| `state_health.mavlink_heartbeat_timeout_ms` | 2000 |
| `state_health.require_*` (attitude, altitude, position estimate, position, home) | true |
| `perception.maximum_age_ms` | 750 |
| `perception.minimum_clearance_m` | 2.5 |
| `perception.hard_minimum_clearance_m` | 2.0 |
| `perception.emergency_stop_distance_m` | 2.5 |
| `perception.failure_action` | `hold` |
| `command.acknowledgement_timeout_ms` / `maximum_retries` | 2000 / 1 |
| `command.reject_unknown_actions`, `reject_out_of_bounds_arguments` | true |
| `failure_actions.dcm_timeout`, `dcm_invalid_output` | `hold` |
| `failure_actions.state_stale` | `hold_then_rtl`, after 5 s |
| `failure_actions.control_lease_lost_rtl_delay_s` | 5 |
| `failure_actions.mavlink_loss`, `companion_computer_loss` | `rtl` |
| `failure_actions.critical_sensor_failure` | `land_or_rtl` |
| `manual_override.*` | Operator first, cancels AI action; the AI may not turn it off |
| `simulation.initial_motor_output_ceiling_percent` | 70 |
| `simulation.episode_timeout_s` | 120 |

This table lists what the file says. How each is enforced: [Safety](../architecture/SAFETY.md).

## Default values

From `config/dcm/default_policy.json`.

| Setting | Value |
| --- | --- |
| `takeoff_altitude_agl_m` | 3 |
| `yaw_rate_deg_s` | 30 |
| `maximum_ground_speed_mps` | 3 |
| `object_standoff_m` | 5 |
| `overflight_clearance_m` | 3 |
| `hold_duration_s` | 1 |
| `survey_area_side_m` | 60 |

## Environment variables

### Cloud model

| Variable | Required | Default |
| --- | --- | --- |
| `ICARUS_LLM_BASE_URL` | Yes | |
| `ICARUS_LLM_API_KEY` | Yes | |
| `ICARUS_LLM_MODEL` | Yes | |
| `ICARUS_VLM_BASE_URL` | No | LLM value |
| `ICARUS_VLM_API_KEY` | No | LLM value |
| `ICARUS_VLM_MODEL` | No | LLM value |
| `ICARUS_VLM_GROUNDING_FORMAT` | No | Manifest (`json_norm1000_xyxy`); also `json_pixel_xyxy` |

### Running

| Variable | Does | Default |
| --- | --- | --- |
| `ICARUS_WAYPOINTS_FILE` | File of named places | None |
| `EDGE_VISION_MANIFEST` | Camera model list | `~/models/edge/MANIFEST.json` |
| `EDGE_MODEL_DIR` | Folder for YOLO and people models | `~/models/edge` |
| `ICARUS_AIRSIM_BINARY` | Default AirSim world for `start-airsim`, `airsim-doctor` | None |
| `AIRVLN_ENV_DIR` | Where cities are downloaded | `third_party/airsim/environments/airvln` |
| `ICARUS_GIT_REVISION` | Version label when there is no Git | `unknown` |

If `EDGE_MODEL_DIR` is changed, set `EDGE_VISION_MANIFEST` to match. The launchers set `GZ_PARTITION`, `GZ_IP`,
`GZ_SIM_RESOURCE_PATH` and `MAVLINK20` themselves; do not set them.

### Setup scripts only

| Variable | Script | Default |
| --- | --- | --- |
| `WEIGHTS_DIR` | `setup-model-runtime` | `~/models/qwen` |
| `CUDA_ARCH` | same | `native` |
| `HF_REPO`, `MODEL_REVISION`, `MODEL_FAMILY` | same | `bartowski/Qwen_Qwen3-4B-Instruct-2507-GGUF`, newest, `qwen` |
| `PRIMARY`, `SECONDARY` | same | Older Q5 and Q4 files |
| `PRIMARY_QUANT`, `SECONDARY_QUANT` | same | `q5_k_m`, `q4_k_m` |
| `CONTEXT_LENGTH`, `DEADLINE_MS` | same | 8192, 15000 |
| `REASONING_MODE`, `REASONING_BUDGET` | same | `auto`, `null` |
| `GPU_LAYERS`, `GPU_MEMORY_MARGIN_MIB` | same | `auto`, 512 |
| `VLM_DIR` | `setup-vlm-runtime` | `~/models/vlm` |
| `VISION_MANIFEST` | `setup-vlm-runtime`, `setup-edge-vision-runtime` | `~/models/vision/MANIFEST.json` |
| `FLIGHT_MANIFEST`, `FLIGHT_ROLE` | `setup-edge-vision-runtime` | `config/dcm/agent-runtime.json`, found automatically |
| `EDGE_YOLO_MODEL` | same | Keeps the installed one, else `yolo11s` |
| `VISION_DIR`, `LLAMA_DIR` | `setup-vision-runtime` (older) | `~/models/vision`, `~/models/llama` |

## dcm-fly flags

| Flag | Default | Does |
| --- | --- | --- |
| `--runtime` | `cloud` | `cloud` or `local`. `llama` is an old name for `local` |
| `--manifest` | `config/dcm/agent-runtime.json` | Model settings file |
| `--mission` | None | Fly one mission and exit |
| `--mode` | `autonomous` | `approval` asks before each flight step |
| `--profile` | `edge-vision` | `default` turns off the YOLO detector profile |
| `--endpoint` | `127.0.0.1:50051` | Drone API address |
| `--max-decisions` | 64 | Most steps in a mission |
| `--timeout-ms` | Manifest | Time per decision |
| `--context-length` | Manifest | Most text the model holds |
| `--show-prompts` | Off | Print what the model receives |
| `--json` | Off | Print the full result |

Exit codes: 0 done, 1 cloud settings missing or crash, 2 not completed, 130 Ctrl+C. Wrong flags also give 2.

Other commands' flags: run them with `--help`, or see [Running the simulators](../guides/SIMULATION-OPERATIONS.md).

## Waypoint file

Lets you use place names in a mission. Example:

```json
{
  "coordinate_frame": "home_relative_ned",
  "entries": [
    {"name": "north gate", "north_m": 20, "east_m": 0, "altitude_agl_m": 5, "heading_deg": 0, "role": "navigation_pose"}
  ]
}
```

| Field | Required | Notes |
| --- | --- | --- |
| `name` | Yes | Unique |
| `north_m`, `east_m` | Yes | Metres from home |
| `altitude_agl_m`, `heading_deg`, `target_altitude_agl_m` | No | |
| `role` | No | `navigation_pose` (default), `observation_pose`, `orbit_center` |

```bash
ICARUS_WAYPOINTS_FILE=my-places.json ./scripts/dcm-fly --runtime local
```

A real example: [`operator_waypoints.edge_people_building.json`](../../tests/fixtures/operator_waypoints.edge_people_building.json).

## Drone API flags

The launchers set these; you rarely need them: `--listen`, `--mavlink-host`, `--mavlink-port`, `--safety-policy`,
`--perception-source` (`gazebo` or `airsim`), `--airsim-lidar-port`, `--simulation-battery-percent`, and the test-only
`--test-mavlink-fault-mode`, `-after-ms`, `-duration-ms`, `-latency-ms`.

In AirSim the launcher sets a fixed battery of 100%. In Gazebo the battery level is live.
