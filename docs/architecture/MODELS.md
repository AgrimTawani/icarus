# Models: the AI parts of Icarus

Icarus uses three AI models. Each has one job, and none of them can move the drone by itself.

| Role | What it does | Where it runs |
|---|---|---|
| **Decision model** (a large language model, LLM) | Reads the mission and the latest results, then picks the next tool to call | Local or cloud |
| **Camera model** (a vision-language model, VLM) | Looks at one camera image and answers one question about it | Local or cloud |
| **Object detector** (YOLO) | Counts objects of a fixed list of types, such as people and cars | Always local |

"Local" means on the same computer as the simulator. "Cloud" means a hosted service reached over the internet.
Everything here has been tested in simulation only. Nothing is approved for real flight.

**In short:** `--runtime cloud` is the default. `--runtime local` works offline. Cloud mode has been tested end to end
only against a stand-in server on the same laptop, never against a real hosted service.

Related: [DCM](DCM.md) (how decisions are used), [Perception](PERCEPTION.md) (how measurements are made),
[Model setup](../guides/MODEL-SETUP.md) (how to install and configure).

## 1. How the models fit together

```mermaid
flowchart TB
    M["Mission loop<br/>fly.py"] -->|"conversation + tools"| R["Runtime<br/>local or cloud"]
    R -->|"one tool call"| M
    M -->|"camera tool"| C["Camera tools"]
    C -->|"image + question"| V["Camera model<br/>local or cloud"]
    C -->|"image"| Y["YOLO detector<br/>always local"]
    V -->|"answer or box"| C
    Y -->|"counts"| C
    C -->|"evidence"| M
    M -->|"checked tool call"| D["Drone API<br/>safety checks"]
```

Two rules hold for every model:

- **A model answer is not a measurement.** A camera model can say "building, here in the picture". The distance comes
  from LiDAR (a laser distance sensor) and depth.
- **A model answer is not an order.** Camera results are marked `flight_authority: false`. A decision model's call must
  pass validation and then the Drone API's own safety checks.

## 2. Choosing local or cloud

The choice is the `--runtime` flag of [`dcm-fly`](../../scripts/dcm-fly), handled in
[select.py](../../python/model_runtime/select.py).

| Flag | Decision model and camera model |
|---|---|
| `--runtime cloud` (default) | Hosted service named by `ICARUS_LLM_*` and `ICARUS_VLM_*` |
| `--runtime local` | llama.cpp server started by Icarus |
| `--runtime llama` | Old name for `local`; still accepted |

There is **no automatic switch** between them. If the cloud settings are missing, the program stops with a message
telling you to use `--runtime local`. If the cloud fails in flight, the mission stops; it does not fall back to local.

The flag picks both models together. The two may use different hosts (see section 4), but there is no setting for
"local decisions, cloud camera" or the reverse.

```mermaid
flowchart TD
    A["dcm-fly --runtime"] --> B{"cloud or local?"}
    B -->|cloud| C{"Settings present<br/>and valid?"}
    C -->|no| X["Exit 1<br/>suggest --runtime local"]
    C -->|yes| D{"Service reachable,<br/>key accepted?"}
    D -->|no| X
    D -->|yes| E["Connect to drone"]
    B -->|local| E
    E --> F["Take control lease,<br/>load YOLO, prepare model"]
    F --> G["Ready for missions"]
```

The cloud check happens **before** the drone is connected or control is taken. The local model starts after.

### Local and cloud compared

| | Local | Cloud |
|---|---|---|
| Works offline | Yes | No |
| Uses this computer's GPU for the LLM and VLM | Yes | No |
| Camera images leave this computer | No | Yes |
| Where a key is needed | Not needed | One key per host |
| Time limit per decision | 60 s | 60 s, including retries |
| Retries after a service error | None; the mission stops | Up to 3 |
| Reply size limit | 768 tokens | 768 tokens |
| Prompt size checked before sending | Yes, exact token count | No; the service's error is used |
| Structured camera answers | Enforced by a grammar (the model can only write allowed text) | JSON schema, then a looser fallback |
| Decision and camera calls at the same time | No, they share one lock | Yes, separate HTTP calls |
| Operator stop during a decision | Local server is stopped | Call is abandoned |
| Tested in flight | Yes, Gazebo and AirSim | Gazebo, against a local stand-in only |

A "token" is a small piece of text, roughly three quarters of a word.

## 3. Local inference

Source: [llama_runtime.py](../../python/dcm/llama_runtime.py).
Settings: [agent-runtime.json](../../config/dcm/agent-runtime.json).

### 3.1 What runs

Icarus starts one `llama-server` process (from the open llama.cpp project) and talks to it over HTTP on `127.0.0.1`.
The port is any free one, chosen at startup.

One model does both jobs. The configured model is **Qwen3.5-4B, Q4_K_M quantization** (weights squeezed to about
4 bits each). It comes with a *projector*: a second file that turns an image into tokens the model can read.

Before starting, Icarus checks three things and refuses to start if any is wrong:

1. The server binary exists.
2. The llama.cpp source is at the pinned version with the recorded patch
   ([runtime_patches.py](../../python/dcm/runtime_patches.py)).
3. The model and projector files match their recorded SHA-256 fingerprints (codes that change if the file changes).

It then waits up to 180 s for the server to report that it is healthy.

### 3.2 Settings

| Setting | Value | Meaning |
|---|---|---|
| `context_length` | 16,384 tokens | Everything the model can hold at once |
| `deadline_ms` | 60,000 | Time limit per decision |
| `reasoning_mode`, `reasoning_budget` | off, 0 | No hidden "thinking" text |
| `gpu_memory_margin_mib` | 512 | GPU memory left free |
| `batch_size`, `micro_batch_size` | 256, 32 | Small work chunks, so rendering keeps its share of the GPU |
| temperature | 0.0 (default) | Pick the most likely answer |

### 3.3 Two slots, one memory pool

A *slot* is a place in the server that remembers one conversation. Icarus uses two:

| Slot | Used for |
|---|---|
| 0 | The mission conversation |
| 1 | Camera questions |

This keeps an image from pushing the mission conversation out of memory. With one shared slot, each camera question
added about 110 MiB of RAM, and a long survey made the next decision take 10 to 11 s
([audit](../research/AUDIT-2026-11-06.md)). The two slots share one memory pool, and the server's extra RAM cache is
turned off.

Room for the camera slot is set aside from the context: the image allowance plus 256 tokens for text.

### 3.4 Prompt cache

Every decision sends the full conversation. Re-reading all of it would be slow, so the server keeps what it has already
read and only processes the new part. This works only if the start of the prompt never changes. Three choices keep it
stable:

- The **tool list is fixed for the whole session**, in flight or on the ground.
- The conversation is **append-only**.
- At startup the model reads the exact system prompt and tool list once (**warming**). If warming fails, the first
  decision is just slower.

| Measured on the recorded requests | Before | After |
|---|---|---|
| Median decision time, one recorded orbit mission | 9.9 s | 2.1 s |
| Model time over same-wording AirSim missions | 346 s | 65 s |

Source: [decision-speed results](../research/LAYA-DECISION-SPEED-RESULTS.md). Most rows there are single flights.

### 3.5 Where the projector goes

The decision model matters most, so it gets the GPU first.

```mermaid
flowchart TD
    A["Start: model + projector on GPU"] --> B{"Did every model layer<br/>fit on the GPU?"}
    B -->|yes| C["Keep it<br/>up to 1024 image tokens"]
    B -->|no| D["Restart: projector on CPU"]
    D --> E["256 image tokens,<br/>lower CPU priority (nice 10)"]
```

The server's own report ("offloaded N/M layers") decides. The lower CPU priority protects the sensor programs: without
it, two AirSim surveys aborted because sensor data went stale.

| Camera question, 24 labelled frames or 10 clear Gazebo frames | Median time |
|---|---|
| Projector on GPU | 0.8 to 1.4 s |
| Projector on CPU, AirSim 640x360 | 2.2 to 2.5 s |
| Projector on CPU, Gazebo 848x480, 256-token cap | 3.2 s |

### 3.6 Time limits and failures

The 60 s limit is real clock time. On a miss, the call is dropped and the server is stopped, because it may still be
working on the old answer. The next decision starts it again. Any late answer is ignored.

### 3.7 Without a projector

If the settings name no projector, the model cannot see. Camera questions then use a separate VLM: the main server is
stopped, a short-lived process answers one question, and the main model reloads afterwards
([vlm.py](../../python/perception/vlm.py)). It is slower, and the separate VLM must be listed in the vision manifest.

## 4. Cloud inference

Sources: [cloud.py](../../python/model_runtime/cloud.py),
[cloud_config.py](../../python/model_runtime/cloud_config.py).

Any **chat-completions-compatible** service can be used: one that accepts `POST <base URL>/chat/completions` with
messages and tools.

### 4.1 Settings

Keys and addresses come only from environment variables. They are never read from a file in the repository.

| Variable | Needed? | If unset |
|---|---|---|
| `ICARUS_LLM_BASE_URL` | Yes | Stops. Example: `https://api.example.com/v1` |
| `ICARUS_LLM_API_KEY` | Yes | Stops |
| `ICARUS_LLM_MODEL` | Yes | Stops |
| `ICARUS_VLM_BASE_URL` | No | Same as the LLM address |
| `ICARUS_VLM_API_KEY` | No | Same as the LLM key |
| `ICARUS_VLM_MODEL` | No | Same as the LLM model |
| `ICARUS_VLM_GROUNDING_FORMAT` | No | `json_norm1000_xyxy` (from the manifest) |

> **If the camera model is on a different host, set `ICARUS_VLM_API_KEY` too.** Otherwise the LLM key is sent to that
> second host.

If the LLM cannot read images, set `ICARUS_VLM_MODEL` to one that can.

Limits come from the `cloud` block of [agent-runtime.json](../../config/dcm/agent-runtime.json):

| Limit | Value | Note |
|---|---|---|
| `deadline_ms` | 60,000 | Per decision. `--timeout-ms` overrides it |
| `max_retries` | 3 | After the first try |
| `context_length` | 16,384 | Recorded only. Nothing in cloud mode enforces it |
| `vision.image_max_side_px` | 1,024 | Longest image side, unless pixel boxes are used |
| `vision.jpeg_quality` | 85 | |
| `vision.minimum_request_interval_s` | 0.5 | Faster requests are refused, not queued |

### 4.2 Startup check

`start()` sends `GET <base URL>/models` with a 5 s limit. It makes no model call. A rejected key, a redirect or an
unreachable host stops the program. Any other reply counts as "reachable", because some services have no such page.
Only the LLM host is checked. The camera host is first contacted when the first image is sent.

### 4.3 One decision

The request contains: model name, messages, tools, `tool_choice: "required"`, temperature 0, and a limit of 768 tokens.
It has no llama.cpp-only fields, so any compatible service can read it.

```mermaid
sequenceDiagram
    participant L as Mission loop
    participant W as Worker thread
    participant S as Hosted service
    L->>W: start, with a 60 s deadline
    W->>S: POST /chat/completions
    S-->>W: 429 or 5xx
    Note over W: wait Retry-After,<br/>else 1, 2, 4 s
    W->>S: POST again (up to 3 retries)
    S-->>W: reply with tool call
    W-->>L: message
    Note over L,W: Deadline or operator stop:<br/>loop leaves at once,<br/>late reply is dropped
```

A wait that would pass the deadline is not taken; the call fails straight away.

### 4.4 What each error means

| What happened | Retried? | Result |
|---|---|---|
| HTTP 429 (too many requests), 500, 502, 503, 504 (service trouble) | Yes | After 3 retries: mission stops |
| Cannot connect, or connection broke mid-reply | Yes | After 3 retries: mission stops |
| No reply before the deadline | No | `DeadlineExceeded`; mission stops |
| HTTP 401 or 403 | No | "rejected the API key" |
| HTTP 3xx (redirect) | No | Refused, so the key never goes to another host |
| 4xx saying the prompt is too long | No | Loop drops its oldest exchange and asks again |
| 4xx saying the tool call was malformed | No | Loop asks once more |
| Reply cut off at the token limit | No | Loop asks once more |
| Any other 4xx | No | `RejectedRequest`; mission stops |
| Reply is not JSON, or has no choices | No | Mission stops |

"Mission stops" means the loop tries to make the drone hold position and reports `incomplete`
([DCM](DCM.md#9-failure-and-recovery)). The second try after a malformed or cut-off reply is the **same request** in
cloud mode; a hosted model has no thinking switch to turn off.

### 4.5 Keeping the key safe

- Sent only in the `Authorization` header.
- `https://` is required. Plain `http://` is allowed only to `localhost`, `127.0.0.1` or `::1`.
- Redirects are never followed.
- Not shown when settings are printed, and not written to messages, statistics or episodes.
- Removed from any service error text kept for diagnosis.

### 4.6 Camera questions in the cloud

**Image.** The camera file (PPM from Gazebo, PNG from AirSim) is converted to JPEG at quality 85. It is shrunk to at
most 1,024 px on its longest side, *unless* boxes are given in pixels, where shrinking would shift the coordinates. It
is sent inside the request as text (base64). A damaged image is refused before anything is sent.

**Answer format.** Icarus asks for a fixed JSON shape (JSON is a simple text format for data):

```mermaid
flowchart TD
    A["Ask with a strict JSON schema"] --> B{"HTTP 400?"}
    B -->|no| C["Use answer"]
    B -->|yes| D["Ask again: plain JSON mode,<br/>schema written in the prompt"]
    D --> E{"Worked?"}
    E -->|yes| F["Remember for this session"]
    E -->|no| G["Question fails<br/>nothing remembered"]
```

Only the loose mode can return the wrong shape. Icarus checks every answer in both modes, and treats a malformed
yes/no answer as "unknown", never as "no".

**Boxes.** Two conventions are supported:

| Value | Box numbers are |
|---|---|
| `json_norm1000_xyxy` (default) | 0 to 1000 across the image |
| `json_pixel_xyxy` | Pixels in the image sent |

If the setting does not match the model, boxes land in the wrong place and target measurement fails or picks the wrong
thing. Check it with `check_cloud_provider.py` before flying.

**Deadlines.** 45 s for a question. The caller's 90 s box limit is not passed to the shared server, so a cloud box
request also uses 45 s.

## 5. What the camera model is asked

Source: [vlm.py](../../python/perception/vlm.py). One image, one question of at most 240 characters. It sees no drone
controls, no mission and no other images.

| Question kind | Answer shape |
|---|---|
| Yes/no | `{"seen": text, "found": true / false / null}` |
| Count | `{"count": number or null, "answer": text}` |
| Description | `{"answerable": true / false / null, "answer": text}` |
| One box | `{"bbox": [x1, y1, x2, y2] or null}` |
| All boxes | `{"bboxes": [...]}`, at most 24 |

`seen` comes before `found` on purpose: the model names what it sees before giving a verdict. Boxes that overshoot the
frame by up to 10 % are clipped; worse ones are rejected.

## 6. The YOLO detector

The `edge-vision` profile (default) runs a pinned YOLO11 file through the Ultralytics package, at 640 px and a 0.35
confidence cut-off ([edge_vision.py](../../python/perception/edge_vision.py)). It uses the GPU if available, else the
CPU. It is loaded before the mission starts, so loading does not compete with sensors in flight.

It knows only its fixed list. Buildings, trees and walls are not on it; those go to the camera model.
Ultralytics is licensed AGPL-3.0.

## 7. When a model misbehaves

| Problem | What Icarus does |
|---|---|
| **Slow** | Deadline passes; hold is requested; mission ends `incomplete` |
| **Wrong tool or bad values** | Validation rejects it; three failures in a row end the mission |
| **Dangerous but valid request** | Drone API safety checks reject or abort it |
| **Says "done" when it is not** | Checked once against the results ([finish check](DCM.md#7-finish-check)) |
| **Sees something that is not there** | Flight to an object needs a LiDAR measurement |
| **Rate limited** | Cloud: waits and retries inside the deadline |
| **Offline at start** | Cloud: refuses to start. Use `--runtime local` |
| **Offline in flight** | Retries, then hold and `incomplete`. No switch to local |
| **Program dies** | Control lease runs out; the Drone API brakes, then returns home ([Safety](SAFETY.md)) |

## 8. What is recorded

Each flight episode ([Episodes](EPISODES-AND-EVALUATION.md)) has a `runtime_provenance` event:

| Runtime | Recorded |
|---|---|
| Local | Model id, family, quantization, file paths and SHA-256, llama.cpp revision, all limits and sampling values, prompt and tool-list versions |
| Cloud | Host names and model names for LLM and VLM, limits, vision settings. Never a key |

Each `agent_decision` event holds the full prompt, tools, reply, time taken and token counts (prompt, cached, newly
read, generated). Cloud adds retries, host and model. The camera result's `runtime` block has the local weights'
fingerprints; for a cloud model those fields are empty except `family: "cloud"`.

A hosted model can change behind the same name. Icarus records the name, so a cloud run cannot be reproduced exactly.

## 9. What has been tested

| Test | Result |
|---|---|
| Local, Gazebo and AirSim missions | [Decision-speed results](../research/LAYA-DECISION-SPEED-RESULTS.md), [audit](../research/AUDIT-2026-11-06.md) |
| Cloud code against a local stand-in server | All provider checks passed; 22 replayed decisions, 0 errors, 20 chose the same tool |
| Cloud code, one Gazebo flight on the stand-in | Completed in 5 decisions; median decision 3.8 s |
| A real hosted service | **Not tested** |
| Cloud in AirSim | **Not tested** |

Details: [cloud results](../research/CLOUD-API-RESULTS.md).

## 10. Adding another service

**If it is chat-completions-compatible, no code is needed.**

1. Set the variables from section 4.1.
2. Run the checks. No simulator is needed:

   ```bash
   .venv/bin/python scripts/autonomy/check_cloud_provider.py
   ```

   It tests the connection, the real 23-tool list, call validation, two yes/no image questions and one box.
   Exit codes: 0 all passed, 1 a failure, 2 bad settings, 3 something was skipped (the image checks need stored test
   frames that are not in git).
3. Compare with recorded flights using
   [replay_decision_latency.py](../../scripts/autonomy/replay_decision_latency.py) and `--runtime cloud`.
4. Fly in simulation.

**If it uses another format**, write a class with the methods the loop uses, and add it to
[select.py](../../python/model_runtime/select.py):

| Method or field | Must do |
|---|---|
| `start()` / `warm(tools)` | Get ready, or raise an error |
| `decide(messages, tools, *, concise=False)` | Return one assistant message |
| `stop()` | Abandon work quickly; called on operator interrupt |
| `vision()` | Return an object with `complete(...)` and `artifact`, or `None` |
| `last_stats` | Token counts of the last call |

Raise `DeadlineExceeded`, `ContextBudgetExceeded` and `IncompleteModelResponse` from
[runtime_config.py](../../python/dcm/runtime_config.py), so the loop can react correctly.

## 11. Limits

- No real hosted service has been tried. Its speed, rate limits and schema rules are unknown.
- No fallback from cloud to local in flight.
- Cloud mode sends camera images, mission text and drone state to the host you configure.
- `stop()` abandons a cloud decision, but not a cloud camera question; that one ends by itself within 45 s.
- The committed settings hold absolute model paths for one computer. Edit them for yours
  ([Model setup](../guides/MODEL-SETUP.md)).
- The default settings name Qwen3.5-4B, but [setup-model-runtime](../../scripts/setup-model-runtime) by default
  installs a different, text-only model.
- With `--profile default`, scene questions use the separate local VLM, even with `--runtime cloud`. Use the default
  `edge-vision` profile for cloud vision.
- Small wording changes can change a small model's choices. One sentence changed about 6 % of recorded decisions
  ([audit](../research/AUDIT-2026-11-06.md)).
