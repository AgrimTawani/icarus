# Model setup

The model is a swappable part of the harness. One flag moves Icarus between a model on your machine and one in the cloud.

Icarus uses three kinds of model:

| Model | Job | Where it runs |
| --- | --- | --- |
| LLM (large language model) | Reads the mission and picks the next step | Local or cloud |
| VLM (vision language model) | Answers questions about a camera image | Local or cloud |
| YOLO | Finds 80 fixed kinds of object, such as people and cars | Always local |

`--runtime cloud` is the default. `--runtime local` needs no internet and keeps images on your machine. The LLM and VLM switch
together. How it works inside: [Models](../architecture/MODELS.md).

## Local model

### Files

| File | What it is |
| --- | --- |
| `~/models/qwen/Qwen_Qwen3.5-4B-Q4_K_M.gguf` | The model, about 3.0 GB |
| `~/models/qwen/mmproj-Qwen_Qwen3.5-4B-f16.gguf` | Its projector, about 0.7 GB. It lets the same model read images. |
| `~/models/edge/yolo/yolo11s.pt` | YOLO detector |
| `third_party/llama.cpp/build/bin/llama-server` | The program that runs the model |

Download commands are in [Getting started](GETTING-STARTED.md), step 3 and 4. `dcm-fly` starts and stops
`llama-server` by itself.

### Manifest

A manifest is a JSON file that says which model files to use. The default is
[`config/dcm/agent-runtime.json`](../../config/dcm/agent-runtime.json).

| Field | Value | Meaning |
| --- | --- | --- |
| `llama_cpp_revision` | pinned commit | Recorded with every flight |
| `context_length` | 16384 | Most text (in tokens) the model can hold |
| `deadline_ms` | 60000 | Time allowed for one decision |
| `reasoning_mode`, `reasoning_budget` | `off`, 0 | No hidden "thinking" text |
| `gpu_memory_margin_mib` | 512 | Graphics memory left free |
| `batch_size`, `micro_batch_size` | 256, 32 | How much text is processed at once |
| `artifacts[].path`, `sha256` | file and checksum | The checksum must match |
| `artifacts[].mmproj_path`, `mmproj_sha256` | projector and checksum | Both or neither |
| `cloud` | limits | Used only by the cloud runtime (below) |

Optional: `temperature` (default 0), `gpu_layers` (default `auto`), `top_p`, `top_k`, `min_p`, `presence_penalty`,
`repetition_penalty`, `seed`. The reader is [`runtime_config.py`](../../python/dcm/runtime_config.py).

The paths in the default file point to `/home/agrim`. On another computer make a copy with your paths, and
pass it with `--manifest`.

### Use a different local model

1. Copy the manifest.
2. Change `path`, `sha256`, `family`, `quantization` and the two `mmproj` fields. Get a checksum with `sha256sum FILE`.
3. Run `./scripts/dcm-fly --runtime local --manifest YOUR_FILE`.

The measured [results](../research/EVALUATION.md) use the model above. Test any other one the same way.

### Camera list

`~/models/edge/MANIFEST.json` lists YOLO and the other camera files. Write it with
`./scripts/setup-edge-vision-runtime`. Set `EDGE_YOLO_MODEL` to `yolo11n`, `yolo11s`, `yolo11m`, `yolo11l` or `yolo11x`
to pick a different size. YOLO comes from Ultralytics under AGPL-3.0
(see [Third-party](../reference/THIRD-PARTY.md)).

## Cloud model

Use a service with a standard chat-completions HTTP API, tool calls, and image input for the camera questions.

Run the check below on your service before you fly. What has been tested so far is on the
[status page](../reference/PROJECT-STATUS.md).

### Settings

Settings are environment variables. Keys are never saved to a file by Icarus.

| Variable | Needed | If not set |
| --- | --- | --- |
| `ICARUS_LLM_BASE_URL` | Yes | Error |
| `ICARUS_LLM_API_KEY` | Yes | Error |
| `ICARUS_LLM_MODEL` | Yes | Error |
| `ICARUS_VLM_BASE_URL` | No | Same as LLM |
| `ICARUS_VLM_API_KEY` | No | Same as LLM |
| `ICARUS_VLM_MODEL` | No | Same as LLM |
| `ICARUS_VLM_GROUNDING_FORMAT` | No | `json_norm1000_xyxy` |

```bash
export ICARUS_LLM_BASE_URL=https://api.example.com/v1
export ICARUS_LLM_MODEL=your-model-name
read -rs ICARUS_LLM_API_KEY && export ICARUS_LLM_API_KEY   # paste the key, press Enter
```

- The URL must start with `https://`. Plain `http://` is allowed only for this computer.
- If the camera model is on a different service, set `ICARUS_VLM_API_KEY` too. Otherwise the main key is sent to it.
- The grounding format says how the model reports a box in an image: `json_norm1000_xyxy` (0 to 1000 scale) or
  `json_pixel_xyxy` (pixels). A wrong choice gives boxes in the wrong place.
- **Camera images leave your computer** when you use the cloud runtime.

Limits in the manifest's `cloud` block:

| Field | Value |
| --- | --- |
| `context_length` | 16384 |
| `deadline_ms` | 60000 (includes retries) |
| `max_retries` | 3 |
| `vision.image_max_side_px` | 1024 |
| `vision.jpeg_quality` | 85 |
| `vision.minimum_request_interval_s` | 0.5 |

### Check the service before flying

This needs no simulator. It makes a few real requests, so it may cost money.

```bash
.venv/bin/python scripts/autonomy/check_cloud_provider.py
```

| Check | Passes when |
| --- | --- |
| `provider_reachable` | The service answers and accepts the key |
| `catalogue_takeoff` | All 23 tools are accepted, and the model answers "take off" with `arm` or `takeoff` |
| `validate_call` | Icarus accepts that answer |
| `condition_true` | It sees the building in a test image |
| `condition_false` | It sees no building in another test image |
| `pixel_box` | Its box around the house lies inside the image |

| Exit code | Meaning |
| --- | --- |
| 0 | Every check passed |
| 1 | At least one failed |
| 2 | A setting is missing or wrong |
| 3 | Nothing failed, but something was skipped. **This is not a pass.** |

The test images are in `output/`, which is not in Git. On a fresh clone the three image checks are skipped and the
code is 3. Use `--frames-dir` to point to a copy.

## Switch

```bash
./scripts/dcm-fly                   # cloud
./scripts/dcm-fly --runtime local   # local
```

You choose the model; Icarus does not switch by itself. If the cloud settings are missing, `dcm-fly` stops before it touches the drone and
exits with code 1. If the connection fails in flight, the mission stops as `incomplete` and the drone is told to hold.

Compare on recorded flights, without a simulator:

```bash
.venv/bin/python scripts/autonomy/replay_decision_latency.py --runtime local logs/episodes/<id>
```

This script's default is `local`.

## Offline tools

`evaluate-dcm` and `observe-dcm` use their own flag: `--runtime llama`. `setup-vision-runtime` installs a detector that
`dcm-fly --profile edge-vision` does not use.
