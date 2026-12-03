# Icarus script map

Scripts are grouped by responsibility. Existing root commands are retained as
stable compatibility entry points; V2 does not delete or silently rename an
operator command used by prior acceptance evidence.

| Area | Canonical location | Stable entry points |
| --- | --- | --- |
| Gazebo simulation | `scripts/simulation/gazebo/` and existing builders in `scripts/simulation/` | `start-sim`, `sim`, `manual-control`, `view-camera` |
| AirSim simulation | `scripts/simulation/airsim/` | `airsim-doctor`, `fetch-airsim-blocks`, `fetch-airvln-environments`, `start-airsim-stack`, `start-airsim-realistic`, `install-airsim-icarus7-module`, `validate-airsim-icarus7-module`, `test-airsim-icarus7-airlib`, `package-airsim-icarus7-environment`, `start-airsim-icarus7`, `start-autonomy-airsim`, `airsim-smoke`, `view-airsim-camera`, `capture-airsim-frame`, `stop-airsim` |
| Autonomous acceptance | `scripts/autonomy/` | `run-mission`, `test-phase8`, `test-phase9`, Phase 12 commands |
| DCM/evaluation | `python/dcm/` with root wrappers | `dcm-fly`, `observe-dcm`, `evaluate-dcm`, `compare-dcm`, `build-dcm-feedback`, `evaluate-dcm-v2-promotion` |
| Perception | `python/perception/` with root wrappers | `detect-image`, `detect-edge-image`, `assess-landing-zone` |
| Data/evidence | `python/dataset_tools/` with root wrappers | `replay-episode`, `export-candidates`, `phase12-campaign` |
| Setup/build | root `scripts/` and `scripts/lib/` | `bootstrap`, `check-workspace`, `check-docs`, `generate-proto`, model setup commands |

Do not remove a legacy wrapper until repository search, documentation migration
and an explicit deprecation release establish that no automated workflow calls
it. Generated `__pycache__` folders and runtime logs are ignored artifacts,
not maintained scripts.

Gazebo sensor integration is owned by `simulation/autopilot_sensor_bridge.py`
and the Gazebo-only `simulation/parameters/gazebo_sensors.parm` defaults (at
repository root). `scripts/simulation/test_autopilot_sensors.py --fly --faults
--proximity-stop`, run with the ArduPilot venv after `start-sim --profile
edge-vision`, tests the three autopilot sensor inputs in a real simulated
flight. See `docs/simulation/GAZEBO-HARDWARE-FIDELITY.md`; this does not change
AirSim or a physical aircraft configuration.

The V2 audit removed no tracked public command: every root file is either a
documented compatibility wrapper or a current build/setup entry point. New
implementation code lives under `scripts/simulation/airsim/`, `scripts/autonomy/`
or `python/`; root-level files remain short operator-facing entry points.
