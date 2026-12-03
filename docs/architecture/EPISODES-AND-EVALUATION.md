# Episodes and evaluation

An **episode** is the saved record of one session with the drone. It lets you see what happened, check that the record was not changed, and test a new model on the same decisions.

Episodes are stored in `logs/episodes/`. Git ignores that folder, so episodes stay on your computer.

Related: [data policy](../archive/architecture/DATA-AND-EVALUATION.md), [research results](../research/README.md), [Phase 10 record](../simulation/PHASE-10-EPISODES.md).

## How it works

```mermaid
flowchart LR
    M["Mission client<br/>connects"] --> R["Episode recorder"]
    S["Drone state and<br/>perception samples"] --> R
    D["Model decisions"] --> R
    A["Commands, replies,<br/>safety checks"] --> R
    R --> E["events.jsonl"]
    E -->|"session ends"| SEAL["Seal: hashes,<br/>manifest, read-only"]
    SEAL --> REP["Strict replay"]
    SEAL --> LAT["Latency report"]
    SEAL --> DEC["Decision replay"]
```

The recorder sits inside the mission client, so `dcm-fly` and the scripted missions all produce episodes. Code: [episode.py](../../python/dataset_tools/episode.py).

State and perception are sampled about 10 times per second at most.

## Files in an episode

The folder name is the start time plus a random ID.

| File | Contents |
| --- | --- |
| `events.jsonl` | Every event, one JSON object per line, in order |
| `manifest.json` | Summary, hashes, code version, outcome |
| `config/` | Copy of the safety policy, scenario, and edge model manifest when used |
| `raw_sensors/` | Gazebo sensor streams, when a recorder was running |
| `feedback.json`, `review_queue.json` | Summary for human review; never applied automatically |
| `edge_vision.jsonl` | Old continuous detector output, only if it existed |

Each event has `seq` (number), `unix_ms`, `monotonic_ns` (a clock that never goes backward), `kind` and `payload`.

Camera and depth pixels are not saved. Session and lease IDs are removed from normal records and replaced with "redacted" in safety-check records. Model messages, including the operator's words, *are* saved.

## Event kinds

| Kind | Written when |
| --- | --- |
| `episode_start`, `episode_end` | Session starts and ends |
| `runtime_provenance` | The model runtime is known: provider host and model names, or the local model's details. Never a key |
| `state`, `perception` | Regular samples |
| `vehicle_event` | The Drone API reports an event |
| `agent_decision` | The model answers: full messages, tools, reply, time, token counts |
| `agent_tool_result` | A chosen tool finishes |
| `agent_finish_check` | The model claimed success but a step had failed |
| `agent_response_retry` | A reply was incomplete and was asked again |
| `guardrail_validation` | Safety check input and result before a command |
| `action_request`, `action_receipt`, `action_status` | Command sent, accepted or refused, progress |
| `action_rpc_error`, `action_stream_reconciliation` | A command call or status stream failed |
| `semantic_detection` | Detector result |
| `semantic_visual_inspection` | VLM answer |
| `semantic_visual_location` | VLM boxes, used in surveys |
| `semantic_target_localization` | Target measurement |
| `semantic_landing_assessment` | Landing check |
| `target_tracking`, `target_anchor` | Target re-measured, or its stored position used |
| `mission_resource_preparation` | Detector warmed up |

Older episodes also contain kinds from removed designs, such as `mission_plan`.

## Sealing

When the session closes, the recorder:

1. Writes `episode_end` and flushes the file to disk.
2. Copies the configuration and sensor files.
3. Stores a SHA-256 hash (a fingerprint of the contents) of the event stream and copied files.
4. Stores the Git revision, plus a hash of the actual source files, including uncommitted ones.
5. Marks the main files read-only.

A crash can leave an episode unsealed. Such an episode has no `manifest.json` and cannot be replayed.

Sealing finds accidental damage and simple edits. It is **not** a digital signature: someone who can rewrite the manifest can also rewrite the hashes.

## Strict replay

Replay checks a sealed episode. It needs no simulator and does not move anything. Code: [replay.py](../../python/dataset_tools/replay.py).

```bash
./scripts/replay-episode logs/episodes/<episode-id>
./scripts/replay-episode --complete logs/episodes/<episode-id>
```

| Check | Normal | `--complete` |
| --- | --- | --- |
| All hashes match | Yes | Yes |
| No missing or out-of-order events; clocks never go backward | Yes | Yes |
| State and perception samples exist | Yes | Yes |
| Every command has a reply, in order | Yes | Yes |
| Every action reached a final state | Yes | Yes |
| No sampling errors were recorded | Yes | Yes |
| A "perception stale" stop has matching sensor age | Yes | Yes |
| C++ safety checks give the same results again | Yes | Yes |
| All required manifest fields exist | No | Yes |
| Raw sensor copy exists (simulation) | No | Yes |
| Two replays give the same result | No | Yes |

The C++ check needs the program `icarus-replay-guardrails`, built by `./scripts/start-autonomy`. Use `--skip-guardrails` to check integrity only.

Replay does not simulate physics or the path planner again. It also does not prove that the mission was done *well*.

AirSim has no raw sensor recorder in this repository, so AirSim episodes cannot pass `--complete`. Use normal replay for them.

## Timing a mission

```bash
.venv/bin/python scripts/autonomy/episode_latency.py logs/episodes/<episode-id>
```

This prints each decision's time and token counts, then the totals. Tokens are the small pieces of text a model reads. "Cached" tokens were already read before and cost little time.

Code: [episode_latency.py](../../scripts/autonomy/episode_latency.py). It reports camera-question time where the event stored it.

## Replaying decisions

This sends the recorded messages to a model again. No drone or simulator is involved. Use it to test a new model, prompt or speed setting.

```bash
# Local model
.venv/bin/python scripts/autonomy/replay_decision_latency.py logs/episodes/<episode-id>

# Cloud model, from the ICARUS_LLM_* settings
.venv/bin/python scripts/autonomy/replay_decision_latency.py logs/episodes/<episode-id> --runtime cloud

# Today's system prompt, every decision
.venv/bin/python scripts/autonomy/replay_decision_latency.py logs/episodes/<episode-id> --current --limit 0
```

This script defaults to **local** and to 12 decisions per episode. `dcm-fly` defaults to cloud.

| Output field | Exact meaning |
| --- | --- |
| `steps` | All replayed decisions |
| `same_tool_as_recorded` | Replayed tool name equals the recorded one, out of `steps` |
| `non_finish_steps` | Steps where the **replayed** answer was not `finish` |
| `same_call_as_recorded` | Same tool **and** identical arguments, counted only over `non_finish_steps` |
| `median_wall_ms_after_first` | Middle decision time, leaving out the first |
| `errors` | Failed decisions (cloud only) |

Two traps:

- `non_finish_steps` looks at the replayed answer. It also includes failed steps, which have no tool.
- A match is not the same as correct. The recorded choice may have been poor, and a different choice may be fine.

Code: [replay_decision_latency.py](../../scripts/autonomy/replay_decision_latency.py).

## Checking a cloud provider

Run this before flying with a new service. It needs no simulator.

```bash
ICARUS_LLM_BASE_URL=https://api.example.com/v1 \
ICARUS_LLM_API_KEY=... ICARUS_LLM_MODEL=... \
  .venv/bin/python scripts/autonomy/check_cloud_provider.py
```

| Check | Passes when |
| --- | --- |
| `provider_reachable` | The service answers and accepts the key |
| `catalogue_takeoff` | "Take off to 3 meters" returns `arm` or `takeoff` from the real 23-tool list |
| `validate_call` | Icarus's own validator accepts that call |
| `condition_true` | It sees the building in a building picture |
| `condition_false` | It sees no building in a road picture |
| `pixel_box` | It returns a box inside the picture |

| Exit code | Meaning |
| --- | --- |
| 0 | All passed |
| 1 | Something failed |
| 2 | Settings missing or unusable |
| 3 | Nothing failed, but something was skipped |

The test pictures are in the Git-ignored `output/` folder. A fresh clone does not have them, so the picture checks are skipped there. Use `--frames-dir` to point to a copy.

These checks have passed only against a local stand-in server. See the [cloud results](../research/CLOUD-API-RESULTS.md).

## How results are judged

```mermaid
flowchart TD
    C["Model says: finish(completed)"] --> Q{"Did the latest call of<br/>each tool succeed?"}
    Q -->|"yes"| O["Outcome: completed"]
    Q -->|"no"| B["Sent back once with<br/>the failed steps listed"]
    B --> N["Model answers again"]
    N -->|"incomplete"| I["Outcome: incomplete"]
    N -->|"completed again"| F["Delivered, marked with<br/>unresolved_failures"]
```

The finish check compares the claim with the tool results. Repeats refused because the goal already holds do not count as failures. Code: [fly.py](../../python/dcm/fly.py).

**The outcome is still the model's own claim.** The manifest says `assessment_source: mission_model` and `independent_mission_verification: false`. A human should check the events and, for important claims, separate camera pictures.

When reporting results:

1. State the number of runs. One flight is one example, not a rate.
2. Keep failed runs.
3. Name the simulator, scenario, seed, model and code version.
4. Measure on AC power. On battery, AirSim stalled and its timings were wrong.
5. Use private simulator truth only after the flight, for scoring.

## Other tools

| Command | Purpose | Note |
| --- | --- | --- |
| `./scripts/test-phase10 [episode]` | Replay unit tests, then strict replay | |
| `./scripts/phase12-campaign <episodes>` | Verified list of episodes with one fingerprint | Runs the `--complete` check |
| `.venv/bin/python scripts/autonomy/evaluate_operator_missions.py --output <dir>` | Flies a set of operator requests | Needs a running simulator; defaults to cloud |
| `.venv/bin/python scripts/autonomy/record_camera_evidence.py --directory <dir> --process <pid>` | Saves pictures and poses during a run | Calls the Gazebo capture script |
| `./scripts/export-candidates <episode> --output <file>` | Lists decisions for review | Every row says "do not train"; held-out episodes are refused |
| `./scripts/evaluate-dcm`, `./scripts/compare-dcm`, `./scripts/evaluate-live-episodes`, `./scripts/check-phase12-gates` | Scoring for the older decision format | See below |

The last row reads `dcm_decision` events. Current missions write `agent_decision` events. So `evaluate-live-episodes` reports no closed-loop decisions for a current mission. Use the replay, latency and decision tools above instead.

## Limits

- Cloud flights leave the manifest's `model` field empty. Read the `runtime_provenance` event instead.
- Episodes are kept only on the local disk. There is no automatic backup or clean-up.
- No independent mission-success scorer exists for free-form requests.
- Most published results have one flight per mission.
- No model has been trained on Icarus episodes.
