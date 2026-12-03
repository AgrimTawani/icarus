# Icarus Third-Party Source Revisions

External source trees are deliberately ignored and recreated beneath
`third_party/` by `scripts/bootstrap` and `scripts/setup-model-runtime`. Icarus-owned changes must
not be made inside those trees.

## Known-Good Local Revisions

Recorded on 2026-09-12:

| Project | Official source | Commit |
| --- | --- | --- |
| ArduPilot | `https://github.com/ArduPilot/ardupilot.git` | `14c871f2732ccc5f5f558d003eb46fb2fe29d832` |
| ArduPilot Gazebo | `https://github.com/ArduPilot/ardupilot_gazebo.git` | `082a0fe231f6e63bc8d1598f1cba461d9e2ea7f5` |
| llama.cpp | `https://github.com/ggml-org/llama.cpp.git` | `1af554f8fc78ba029665a47b839484d9763e2a75` |

llama.cpp is fetched by `scripts/setup-model-runtime` rather than the
simulation bootstrap, because building it compiles CUDA kernels that only the
local model runtime needs. It reads the same lock file, so the pinned
revision is authoritative either way. Pinning it matters for the same reason
the model checksum does: llama.cpp changes sampling defaults, chat-template
handling and GGUF parsing frequently, and an unpinned runtime would let those
changes silently alter model comparisons.

These commits are enforced by
`config/dependencies/third_party.lock.json`. The bootstrap fetches and checks
out those immutable revisions instead of following upstream branches. Existing
dirty third-party checkouts are rejected rather than overwritten. To inspect
the active revisions:

```bash
./scripts/check-workspace --scope simulation
```

Review and comply with each upstream project's license. The supplied/custom
mesh provenance is documented separately in the `VEHICLE-*` documents and
`simulation/models/` metadata.

## AerialClaw-derived code

`python/simulation/airsim_rpc.py` derives its synchronous msgpack framing from
`_reference/AerialClaw/adapters/airsim_rpc.py` at commit
`e01adaa73c38fb10ec4bc5e8c0f71915cc7490a8`. AerialClaw is MIT licensed,
Copyright (c) 2026 XDEI Group. Icarus retains only read-only sensor calls;
AerialClaw movement and pose APIs are intentionally excluded.

## Edge vision provenance

The experimental, simulation-only `edge-vision` profile uses
`ultralytics/yolo11` (currently `yolo11s`, selected by the perception manifest)
for 640 px detection. Historical runs used `yolo11n`.
Ultralytics is AGPL-3.0; this dependency is research-only until a commercial
licensing decision or a permissively licensed replacement is made.
The local runtime answers camera questions with Qwen3.5-4B and its projector
(hashes in `config/dcm/agent-runtime.json`). The setup script also installs the
older Qwen2.5-VL-3B (`ggml-org/Qwen2.5-VL-3B-Instruct-GGUF`, pinned in
`scripts/setup-vlm-runtime`). Check each model's licence at its source. Answers
are qualitative evidence only, with no flight authority. Exact local hashes and source revision are recorded in
`~/models/edge/MANIFEST.json`.

The deterministic edge scenario also provisions version 1 of Mingfei's Gazebo
Fuel `actor` model to `~/models/edge/gazebo_fuel_cache/`. It is CC-BY-4.0 and
its per-file checksums are included in `~/models/edge/MANIFEST.json`. The
generated world uses only that local pinned copy; the simulator does not fetch
Fuel assets while a mission is running.

## AirVLN city environments

`scripts/fetch-airvln-environments` installs the external AerialVLN Simulators
v2 archive from `shuboliu/aerialvln-simulators` beneath ignored
`third_party/airsim/environments/airvln/`. The 25 near-realistic Unreal/AirSim
city scenarios are published under **CC BY-NC 4.0**. They are optional,
non-commercial research assets and are never committed or redistributed with
Icarus. Dataset version, source URL, declared size and archive digest live in
`config/simulation/airsim/airvln-simulators.json`.

AirVLN is Copyright its respective authors. Research using the environments
should cite *AerialVLN: Vision-and-Language Navigation for UAVs* (ICCV 2023)
as requested by the upstream project. AerialClaw's separate Shanghai/OpenFly
binary is not public in its repository and is not bundled or represented as
an Icarus asset.
