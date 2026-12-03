# Third-party software and assets

Outside source code is downloaded into `third_party/` by `scripts/bootstrap` and `scripts/setup-model-runtime`. Git ignores
that folder. Do not edit anything in it. Review and follow each project's own licence.

Icarus itself has no licence file. See [Project status](PROJECT-STATUS.md#licensing).

## Pinned source

| Project | Official source | Commit |
| --- | --- | --- |
| ArduPilot | `https://github.com/ArduPilot/ardupilot.git` | `14c871f2732ccc5f5f558d003eb46fb2fe29d832` |
| ArduPilot Gazebo | `https://github.com/ArduPilot/ardupilot_gazebo.git` | `082a0fe231f6e63bc8d1598f1cba461d9e2ea7f5` |
| llama.cpp | `https://github.com/ggml-org/llama.cpp.git` | `1af554f8fc78ba029665a47b839484d9763e2a75` |

The lock file [`third_party.lock.json`](../../config/dependencies/third_party.lock.json) sets these commits. The setup scripts
check out exactly these versions and refuse a checkout that has been changed. `setup-model-runtime` downloads llama.cpp. Pinning
it keeps model comparisons fair, because llama.cpp can change how it samples and formats text.

Check what you have:

```bash
./scripts/check-workspace --scope simulation
```

Aircraft mesh sources are in [Aircraft](../vehicle/AIRCRAFT.md) and the `simulation/models/` metadata.

## Code derived from AerialClaw

| Fact | Value |
| --- | --- |
| Icarus file | `python/simulation/airsim_rpc.py` (message framing only) |
| Source | `adapters/airsim_rpc.py` in AerialClaw |
| Commit | `e01adaa73c38fb10ec4bc5e8c0f71915cc7490a8` |
| Licence | MIT, Copyright (c) 2026 XDEI Group |

Icarus keeps only the read-only sensor calls. AerialClaw's movement and pose calls are left out.

## Models

| Model | Source | Licence |
| --- | --- | --- |
| YOLO (`ultralytics/yolo11`; `yolo11s`, 640 px, chosen by the camera manifest) | Ultralytics | **AGPL-3.0**. Research only until a commercial licence or a permissive replacement |
| Qwen3.5-4B and projector | Hashes in `config/dcm/agent-runtime.json` | Check at its source |
| Qwen2.5-VL-3B (installed by the camera setup script) | `ggml-org/Qwen2.5-VL-3B-Instruct-GGUF`, pinned in `scripts/setup-vlm-runtime` | Check at its source |

`~/models/edge/MANIFEST.json` records the exact local hashes and source revision. Vision answers are descriptions; they have no
flight authority.

## Gazebo people

The `edge-vision` world uses version 1 of Mingfei's Gazebo Fuel `actor` model, under **CC-BY-4.0**. It is stored in
`~/models/edge/gazebo_fuel_cache/`, with a checksum for each file in `~/models/edge/MANIFEST.json`. The world uses only this local
copy. Nothing is downloaded during a mission.

## AirVLN cities

| Fact | Value |
| --- | --- |
| Contents | 25 Unreal/AirSim city scenes: AerialVLN Simulators v2 |
| Source | `shuboliu/aerialvln-simulators` |
| Licence | **CC BY-NC 4.0**. Non-commercial research only |
| Installed by | `scripts/fetch-airvln-environments`, into `third_party/airsim/environments/airvln/` |
| Version, URL, size and digest | `config/simulation/airsim/airvln-simulators.json` |

The cities are optional. They are never committed or redistributed with Icarus. AirVLN is Copyright its respective authors.
Research that uses them should cite *AerialVLN: Vision-and-Language Navigation for UAVs* (ICCV 2023), as the project asks.
AerialClaw's separate Shanghai/OpenFly program is not public in its repository. It is not bundled, and is not an Icarus asset.
