# DCM: the part that decides what to do next

The **DCM** (Decision and Control Model) is a Python program that flies a mission one step at a time. It asks an AI
model "what next?", checks the answer, runs it, and shows the model what really happened. Then it asks again.

Why it exists: an operator says "find the building and fly around it". Nobody knows where the building is yet, so the
plan cannot be fixed in advance. The DCM decides after each result instead.

| The DCM **is** | The DCM **is not** |
|---|---|
| A loop: ask, check, run, report | A flight controller |
| A caller of the Drone API | A holder of any MAVLink connection (the drone's message protocol) |
| Limited to a fixed list of 23 tools | Able to write code or invent commands |
| Free to choose the order of steps | Able to override a safety rejection |

Everything here is simulation only. Nothing is approved for real flight.

Main source: [fly.py](../../python/dcm/fly.py). Start here for the rest: [system overview](README.md),
[Models](MODELS.md), [Drone API](DRONE-API.md), [Safety](SAFETY.md).

## 1. Startup

Source: [fly_cli.py](../../python/dcm/fly_cli.py), run by [dcm-fly](../../scripts/dcm-fly).

```mermaid
flowchart TD
    A["Read settings,<br/>pick local or cloud"] --> B["Cloud only: check host and key"]
    B --> C["Connect to Drone API<br/>127.0.0.1:50051"]
    C --> D["Check required capabilities,<br/>start recording"]
    D --> E["Take the control lease,<br/>renew every 3 s"]
    E --> F["Load the YOLO detector"]
    F --> G["Start or warm the model"]
    G --> H["Wait for a mission"]
```

The **control lease** is permission to command the drone, for a limited time. A background thread renews it, so a slow
model does not lose it. If the whole program dies, the lease runs out and the Drone API takes over
([Safety](SAFETY.md)).

Useful options:

| Option | Default | Meaning |
|---|---|---|
| `--runtime` | `cloud` | Where the models run |
| `--mode` | `autonomous` | Or `approval`: ask before each flight action |
| `--profile` | `edge-vision` | Which detector and camera setup |
| `--max-decisions` | 64 | Most model decisions per mission |
| `--mission` | none | Fly one mission and exit |
| `--timeout-ms` | from settings (60,000) | Time limit per decision |
| `--show-prompts`, `--json` | off | Print prompts; print the result as JSON |

With `--mission`, the exit code is 0 only if the mission completed, else 2.

## 2. The decision loop

```mermaid
sequenceDiagram
    participant L as Loop
    participant D as Drone API
    participant M as Model
    participant T as Tool executor
    loop until finish or a stop condition
        L->>D: read state, health, perception
        L->>L: add vehicle-state line
        L->>M: conversation + fixed tool list
        M-->>L: one tool call
        L->>L: check name and values
        L->>T: run it
        T->>D: guarded action, wait until it ends
        D-->>T: final status
        T-->>L: result (the receipt)
        L->>L: add short result to conversation
    end
```

### Step 1: capture context

[agent_context.py](../../python/dcm/agent_context.py) reads the drone's state, health and perception in parallel, plus
stored depth readings and measured targets if available. It marks each as fresh or not:

| Data | Fresh if no older than |
|---|---|
| State | 500 ms |
| Health | 2,000 ms |
| Perception | 750 ms |

If a source fails, it is marked "not available" instead of crashing the loop. It never waits for a new image.

### Step 2: write the vehicle-state line

The model does not get the full data. It gets one line, added to the latest message:

```text
Vehicle state: airborne; armed; altitude 5.0 m above home; heading 330 deg; position north 0.0 m, east -0.0 m.
```

It also lists measured targets and saved waypoint names, if any. The first step adds the default values:

```text
Defaults: takeoff altitude 3.0 m, object standoff 5.0 m, overflight clearance 3.0 m, turn rate 30.0 deg/s, ground speed 3.0 m/s, survey area 60.0 m square.
```

These come from [default_policy.json](../../config/dcm/default_policy.json). They apply only when the operator gave no
value.

### Step 3: build the tool list

The same 23 tools are offered at every step. Speed limits from the Drone API, detector types and waypoint names are
filled in once. Keeping the list identical lets the model server reuse work it has already done
([prompt cache](MODELS.md#34-prompt-cache)).

### Step 4: ask the model

The call runs on a side thread, and the loop checks for operator commands every 0.05 s. So "stop" works even while the
model is thinking. The model must answer with a tool call. Time limit: 60 s.

### Step 5: validate

Only the **first** tool call is used; extra ones are dropped. It must be:

- a tool on the list,
- with values that match its schema (the rules for its inputs),
- with ordinary numbers only (no infinity or "not a number"),
- naming only targets that have really been measured.

A bad call is sent back to the model as `INVALID_ARGUMENT`, and nothing runs.

### Step 6: run it

[agent_tools.py](../../python/dcm/agent_tools.py) turns the call into a Drone API request. Each request carries a unique
id, the lease, the last seen state number, and an expiry of 5 s. The Drone API checks it again, flies it, and reports a
final status. If the status stream breaks, the old action is confirmed finished or cancelled before any new one is sent.

### Step 7: record and report back

The full result, the **receipt**, is saved in the episode. The model gets a short version: status, message, reason and
selected measurements. Then the loop repeats.

## 3. The conversation

The conversation starts with the [system prompt](../../config/dcm/prompts/system.md) (the pilot's rules) and the
mission. After that, each step adds two messages: the tool call and its result.

- **Append-only.** Earlier messages are not edited. The model's free text next to a tool call is recorded in the
  episode but not added to the conversation.
- **Too long?** The oldest call-and-result pair is removed, and the model is asked again. The system prompt and mission
  are never removed. If nothing is left to remove, the mission stops.
- **Cut-off or unreadable reply?** The model is asked once more. Nothing has been executed.
- **Plain text instead of a tool call?** It is shown to the operator as a question. Text is never read as a command.
- **Questions.** `ask_user` pauses the mission. The answer continues the *same* conversation.
- **Next mission.** Starts fresh, with one line about the previous mission for reference.

Sensor text and camera answers are data. The only instructions come from the system prompt and the operator.

## 4. The tools

The fixed list is `AGENT_TOOLS` in [agent_tools.py](../../python/dcm/agent_tools.py). Full details:
[Tool catalogue](../reference/TOOL-CATALOGUE.md).

| Group | Tools | Moves the drone? |
|---|---|---|
| Basic flight | `arm`, `disarm`, `takeoff`, `land`, `return_home`, `hold`, `cancel` | Yes (arm/disarm switch motors) |
| Moves | `yaw`, `face_heading`, `move_relative`, `goto`, `orbit`, `fly_pattern` | Yes |
| Object flight | `approach_target`, `overfly_target` | Yes |
| Skills | `search_for_object`, `survey_count` | Yes |
| Looking | `detect`, `inspect_scene`, `localize_target` | Only if asked to look in another direction |
| Checking | `assess_landing_zone` (Gazebo only) | No |
| Talking | `ask_user`, `finish` | No |

Circling an object is `orbit` with an object destination. `disarm` is refused in flight by the safety checks, not by the
tool list.

### Destinations

`goto`, `orbit`, `approach_target` and `overfly_target` take a typed destination
([destinations.py](../../python/dcm/destinations.py)), so the model cannot mix up a place and an object:

| Type | Meaning | Used by |
|---|---|---|
| `coordinates`, `home`, `launch`, `named_waypoint` | A known point | `goto`, `orbit` (named points only if marked as an orbit centre) |
| `visible_object` | Something to find in the camera and measure now | `orbit`, `approach_target`, `overfly_target` |
| `registered_target` | Something already measured | `orbit`, `approach_target`, `overfly_target` |

`home` is the autopilot's home. `launch` is where the drone actually took off. They can differ.

### Skills

Skills are short fixed programs made of ordinary tools ([skills.py](../../python/dcm/skills.py)). One model decision
replaces many. Every move inside still goes through all safety checks.

**Search** (`search_for_object`): look, turn, look again.

| Bound | Value |
|---|---|
| Turn per step | 30 deg default (5 to 90) |
| Turn speed | 30 deg/s default (5 to 60) |
| Total turn | 360 deg default (at most 1,080) |
| Retries of a failed turn | 1 |

It stops at the first view where the camera model says yes. So it cannot count things.

**Acquisition** (automatic, when flying to a `visible_object`): centre the object, measure it, step closer if it is too
far to measure. LiDAR is a laser distance sensor.

| Bound | Value |
|---|---|
| Attempts | 5 |
| Centred means within | 8 deg |
| Step forward | at most 4 m, at 1.5 m/s |
| Never step to within | 7 m of a LiDAR return ahead (no step if less than 1 m remains) |

It always aims for the *nearest* match. No measured target means no approach, orbit or overflight. The short steps above can still happen while trying to measure it.

**Survey** (`survey_count`): fly an area once while a second thread counts objects in the images. Each sighting is
placed on the ground assuming flat ground, and sightings within 8 m are merged. Speed is 2 m/s by default. Lane spacing
is 80 % of the camera's view. Positions are approximate, and two real objects less than 8 m apart can be counted as one.

## 5. The same-view gate

Source: [viewpoint_gate.py](../../python/dcm/viewpoint_gate.py).

The camera model may say "yes, a building", while measurement finds nothing. Looking again from the same spot cannot
settle that. So the gate blocks it:

```mermaid
stateDiagram-v2
    [*] --> Open
    Open --> SaidYes: camera says found
    SaidYes --> Open: not found, or drone moved
    SaidYes --> Blocked: measurement finds nothing
    Blocked --> Open: a move succeeds
```

While blocked, `inspect_scene`, `localize_target` and any `visible_object` destination return `VIEWPOINT_REQUIRED` and
do nothing. The message suggests a turn, a question or finishing as incomplete. The gate never chooses the move itself.

## 6. Other checks before a move

- **Looking sideways on the ground:** if a view needs a turn and the drone is landed, the operator is asked.
- **Orbit with a camera:** the geometry is checked first. If the target would be out of view, the operator is asked what
  may change; altitude and radius are never changed silently.
- **Heading:** a turn counts as done only if measured within 5 deg.
- **Expired arming:** if takeoff is rejected and the drone is confirmed disarmed on the ground, it re-arms and tries
  once more.

## 7. Finish check

The model ends a mission with `finish`, giving an outcome: `completed`, `incomplete`, `rejected` or `cancelled`.

If it says `completed`, the loop looks at the latest result of each tool used. If any failed, the claim is returned
**once**, naming the failed steps. A second claim is delivered, but tagged with `unresolved_failures`.

Two kinds of failure are ignored: a blocked repeat look (`VIEWPOINT_REQUIRED`), and a request refused because it was
already true (`REASON_CODE_ALREADY_...`).

This checks receipts, not the real world. The result is the model's own report, recorded as
`independent_mission_verification: false`.

## 8. Every stop condition

| Condition | Constant | Mission status |
|---|---|---|
| Model calls `finish` | finish check once | The outcome it gave |
| Model calls `ask_user`, or sends text with no tool | | `awaiting_user` |
| A tool needs the operator's choice | `requires_user_choice` | `awaiting_user` |
| Bad or failed calls in a row | `MAX_CONSECUTIVE_FAILURES` = 3 | `incomplete` |
| The same call fails, even with others in between | 3 times | `incomplete` |
| Decisions used up | `--max-decisions` = 64 | `incomplete` |
| Operator safety command | checked every 0.05 s | `cancelled` |
| Operator says no in approval mode | | `cancelled` |
| `cancel` succeeds | | `cancelled` |
| Model deadline, connection or other error | 60 s per decision | `incomplete`, after trying to hold |
| Reply unusable twice | 1 retry | `incomplete`, after trying to hold |
| Prompt too long, nothing left to drop | | `incomplete`, after trying to hold |

Bad and failed calls share one counter; any success resets it. Invalid calls also use up a decision. The decision count
continues after an operator's answer, but the failure counters start again.

## 9. Failure and recovery

| What fails | What happens |
|---|---|
| A tool | Result goes to the model; it may retry. The prompt says retry a motion once |
| The model or the loop | The loop sends `hold` if airborne and not under manual control |
| `hold` itself | Reported as "could not confirm hold" |
| Camera question | `FAILED` or `OBSERVATION_UNAVAILABLE`; never turned into "no" |
| Stale sensors, obstacle too close, low battery | Drone API aborts or rejects, whatever the model wants |
| Lost connection to an action | Old action is settled first; otherwise no new command is sent |
| DCM program crashes | Lease expires; Drone API brakes, then returns home |
| Session ends normally or by Ctrl+C | Return home; if that fails, land |
| Pilot takes manual control | The DCM would not command recovery, but the takeover signal is [not connected](SAFETY.md#known-gaps) |

One gap to know: when a mission ends `incomplete` through *repeated failures* or the *decision limit*, the loop sends no
extra `hold`. The drone stays in whatever state the last action left, until the next mission or the end of the session.

## 10. Operator commands

Source: [operator_control.py](../../python/dcm/operator_control.py),
[console.py](../../python/dcm/console.py). Type these at any time, even while the model is thinking:

| Type | Action |
|---|---|
| `/hold`, `/stop`, or `hold`, `stop` | Hold position |
| `/land`, or `land`, `land now` | Land here |
| `/rtl`, or `rtl`, `return home`, `return to home`, `go home` | Return home |
| `/abort`, or `abort` | Return home |

What happens: the running action is cancelled, the model call is abandoned, the safety action is sent through the
normal guarded path, and the mission ends. A later, different command replaces an earlier one (at most 4). Any other
text typed in flight is thrown away, so it can never become the next mission.

Between missions: `/state`, `/prompts on|off`, `/mode approval|autonomous`, `/quit`.

### Autonomous and approval mode

| Mode | Behaviour |
|---|---|
| `autonomous` (default) | Each checked call runs at once |
| `approval` | The operator must type `y` before each flight tool or skill. Anything else ends the mission |

In approval mode, camera tools are not asked about. Note: a camera tool told to look in another direction can turn the
drone without asking. Search and survey are approved once, as a whole.

## 11. A real example

Recorded Gazebo episode `20261118T042512_11db69c9e184` (18 November 2026). It used the cloud code path against a
stand-in server on the same laptop. Trimmed, values unchanged.

> **Mission:** Go up to about 5 meters, look around until you find a building, then fly around it once keeping the
> camera pointed at it, and come back and land.

| # | Model's call | Result | Decision time |
|---|---|---|---|
| 1 | `takeoff {"target_altitude_agl_m":5}` | `SUCCEEDED`: takeoff altitude reached | 10.1 s |
| 2 | `search_for_object {"visual_query":"building","clockwise":true,"step_deg":30,"rate_deg_s":30,"max_sweep_deg":360,"camera":"forward_d435i"}` | `SUCCEEDED`: visible at heading 330 deg after turning 240 deg (9 views) | 4.0 s |
| 3 | `orbit {"destination":{"type":"visible_object","visual_query":"building","view":"current","standoff_m":5},"camera":"forward_d435i","revolutions":1}` | `SUCCEEDED`: swept 360.3 deg, largest radius error 0.12 m, closest clearance 5.16 m | 3.8 s |
| 4 | `return_home {"land_at_home":true}` | `SUCCEEDED`: returned home and landed | 1.4 s |
| 5 | `finish {"outcome":"completed","message":"Took off to 5 m, searched for building (found at 330 deg), ..."}` | Delivered | 2.2 s |

What each step shows:

- **Step 2** was one decision, but nine camera questions.
- **Step 3** was one decision too. Inside it, acquisition measured the building at 13.71 m and gave it an id. Only the
  wall facing the drone had been measured, so the result says the unseen side was *assumed* to be as deep as the 8 m
  face.
- The first decision read 8,402 tokens. After that 97 to 99 % of each prompt came from the cache.

What the model saw after step 2:

```json
{"status":"SUCCEEDED","message":"building visible at heading 330 deg after turning 240 deg. Seen by the camera, not measured yet: ...","evidence":{"found":true,"answer":"building, wall, ground, people"}}
```

```text
Vehicle state: airborne; armed; altitude 5.0 m above home; heading 330 deg; position north 0.0 m, east -0.0 m.
```

## 12. Limits

- **Simulation only.** No real drone has flown with this.
- **Small models are fragile.** Close choices can flip with tiny changes in wording or numbers
  ([audit](../research/AUDIT-2026-11-06.md)).
- **"Take a look around" is shallow.** There is no turn-and-describe tool; one flight looked in one direction only.
- **No memory between missions** except one line. Measured targets last only for the session.
- **Success is self-reported**, apart from the finish check.
- **A doubtful "yes" counts as yes.** "Possible structure" can be accepted as found. The LiDAR step still blocks an
  approach to it.
- **Search has no distance.** It says seen, not how far.
- **No cloud-to-local fallback in flight** ([Models](MODELS.md)).
- Other programs in `python/dcm`, such as the older planners, scans and promotion tools, are not part of this live loop
  unless named above.
