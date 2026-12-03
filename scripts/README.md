# Scripts

Every command you run is a short file in this folder. The code behind it lives in `scripts/simulation/`, `scripts/autonomy/` or
`python/`. Command names stay stable, because automated runs call them.

| Job | Commands | Code |
| --- | --- | --- |
| Fly a mission | `dcm-fly`, `run-mission` | `python/dcm/`, `scripts/autonomy/` |
| Gazebo | `start-sim`, `sim`, `start-autonomy`, `manual-control`, `view-camera` | `scripts/simulation/` |
| AirSim | `start-airsim-realistic`, `start-airsim-stack`, `start-autonomy-airsim`, `stop-airsim`, `view-airsim-camera`, `capture-airsim-frame`, `airsim-doctor`, `airsim-smoke`, `fetch-airsim-blocks`, `fetch-airvln-environments` | `scripts/simulation/airsim/` |
| Custom AirSim drone | `start-airsim-icarus7`, `install-airsim-icarus7-module`, `validate-airsim-icarus7-module`, `test-airsim-icarus7-airlib`, `package-airsim-icarus7-environment` | `scripts/simulation/airsim/` |
| Flight tests | `test-phase8`, `test-phase9`, `test-phase12-low-battery`, `test-phase12-narrow-route` | `scripts/autonomy/` |
| Perception | `detect-image`, `detect-edge-image`, `assess-landing-zone` | `python/perception/` |
| Recordings | `replay-episode`, `export-candidates` | `python/dataset_tools/` |
| Offline evaluation | `observe-dcm`, `evaluate-dcm`, `compare-dcm`, `build-dcm-feedback`, `evaluate-dcm-v2-promotion`, `phase12-campaign` | `python/dcm/`, `python/dataset_tools/` |
| Set up and check | `bootstrap`, `check-workspace`, `check-docs`, `generate-proto`, `setup-model-runtime`, `setup-edge-vision-runtime` | `scripts/`, `scripts/lib/` |

Full list: [Repository map](../docs/reference/REPOSITORY-MAP.md). How to use them:
[Running the simulators](../docs/guides/SIMULATION-OPERATIONS.md).

## Rules

- Remove a command only after a search shows that no document or automated run uses it.
- Put new code in `scripts/simulation/airsim/`, `scripts/autonomy/` or `python/`. Keep the command file short.
- `__pycache__` and logs are generated. Git ignores them.

## Autopilot sensor test (Gazebo)

`simulation/autopilot_sensor_bridge.py` feeds Gazebo sensors to ArduPilot, with defaults in
`simulation/parameters/gazebo_sensors.parm`. Test the three inputs in a simulated flight after
`./scripts/start-sim --profile edge-vision`:

```bash
third_party/ardupilot/.venv/bin/python scripts/simulation/test_autopilot_sensors.py --fly --faults --proximity-stop
```

More: [Gazebo](../docs/simulation/GAZEBO.md).
