# Drone API

The Drone API is the only door to the aircraft. It is a C++ program called `icarus-drone-api`.
Programs above it ask for actions such as "take off" or "go to this point". The Drone API checks
each request, flies it, watches it, and reports how it ended.

It exists so that the language model never controls the aircraft directly. A model can be slow or
wrong. The Drone API is ordinary, testable code with fixed limits.

Everything described here is simulation only. Nothing is approved for real flight.

## Words used here

| Word | Meaning |
| --- | --- |
| API | Application programming interface: the set of requests a program accepts |
| RPC | Remote procedure call: calling a function that runs in another program |
| gRPC | The RPC system used here. Messages are defined in `.proto` files (Protocol Buffers) |
| DCM | Decision and Control Model: the Python mission loop plus the model it asks. See [DCM](DCM.md) |
| MAVLink | The message language spoken to the autopilot. See [MAVLink gateway](MAVLINK-GATEWAY.md) |
| NED | North, east, down: position axes in metres. Down is positive, so higher means a smaller number |
| LiDAR | A laser sensor that measures distance to objects |
| RTL | Return to launch: the autopilot flies home and lands |
| EKF | Extended Kalman filter: the autopilot's estimate of where it is, made by combining sensors |

## What is inside

```mermaid
flowchart TD
  client["Python client (DCM)"] -->|gRPC| server["Service layer"]
  server --> auth["Authority manager"]
  server --> exec["Mission executor"]
  exec --> guard["Guardrails"]
  exec --> store["Action store"]
  exec --> plan["Local planner"]
  exec --> gw["MAVLink gateway"]
  sup["Safety supervisor"] --> gw
  gw --> state["State engine"]
  state --> exec
  state --> sup
  percep["Perception engine (LiDAR)"] --> exec
  percep --> sup
  gw <-->|TCP| ap["ArduPilot"]
```

| Part | Job | Source |
| --- | --- | --- |
| Service layer | Receives RPCs and checks sessions | [drone_api_server.cpp](../../cpp/drone_api/drone_api_server.cpp) |
| Authority manager | Decides who may command the vehicle | [authority_manager.cpp](../../cpp/drone_api/authority_manager.cpp) |
| Guardrails | Accepts or rejects each action | [guardrails.cpp](../../cpp/guardrails/guardrails.cpp) |
| Action store | Remembers every action and its state | [action_store.cpp](../../cpp/mission_executor/action_store.cpp) |
| Mission executor | Runs one action at a time | [action_executor.cpp](../../cpp/mission_executor/action_executor.cpp) |
| Local planner | Finds a path around obstacles | [local_planner.cpp](../../cpp/local_planner/local_planner.cpp) |
| State engine | Holds the latest vehicle state | [state_engine.cpp](../../cpp/state_engine/state_engine.cpp) |
| Perception engine | Holds the latest LiDAR obstacle map | [perception_engine.cpp](../../perception/perception_engine.cpp) |
| Safety supervisor | Independent watchdog. See [Safety](SAFETY.md) | [safety_supervisor.cpp](../../cpp/safety_supervisor/safety_supervisor.cpp) |

## Starting it

[`scripts/start-autonomy`](../../scripts/start-autonomy) (Gazebo) and
[`scripts/start-autonomy-airsim`](../../scripts/start-autonomy-airsim) (AirSim) build the program and
run it. [main.cpp](../../cpp/drone_api/main.cpp) then:

1. loads the safety policy;
2. connects to ArduPilot and waits up to 45 s for a heartbeat, a global position and a local position;
3. starts the LiDAR source and waits up to 15 s for a fresh obstacle map;
4. opens the gRPC port and prints `ICARUS_DRONE_API_READY`.

If steps 1 to 3 fail, the program exits and no API is offered.

| Option | Default | Meaning |
| --- | --- | --- |
| `--listen` | `127.0.0.1:50051` | gRPC address |
| `--mavlink-host`, `--mavlink-port` | `127.0.0.1`, `5760` | ArduPilot address |
| `--safety-policy` | `config/safety/v1.yaml` | Limits file |
| `--perception-source` | `gazebo` | `gazebo` or `airsim` |
| `--airsim-lidar-port` | `41452` | UDP port for AirSim LiDAR |
| `--simulation-battery-percent` | off | Test only: replaces the battery percentage. The AirSim launcher passes 100 |
| `--test-mavlink-fault-*` | off | Test only: simulate link loss or delay |

## Services and RPCs

Defined in [drone_api.proto](../../proto/icarus/v1/drone_api.proto). "Stream" means the server keeps
sending messages until the caller stops.

| Service | RPC | What it does |
| --- | --- | --- |
| SessionService | `Connect` | Opens a session and returns a session ID. API major version must be `1` or empty |
| | `CloseSession` | Ends the session |
| | `GetCapabilities` | Lists supported features and the speed and distance limits in force |
| AuthorityService | `AcquireControl` | Asks for the control lease |
| | `RenewControl` | Extends the lease |
| | `ReleaseControl` | Gives the lease back |
| StateService | `GetState` | Latest vehicle state |
| | `WatchState` | State stream, 1 to 20 per second |
| | `GetHealth` | Ready to arm? Ready to navigate? What blocks it? |
| | `WatchEvents` | Event stream (currently ArduPilot status text) |
| PerceptionService | `GetPerception` | Latest LiDAR summary. Object clusters only if requested |
| | `WatchPerception` | Summary stream, 1 to 20 per second |
| ActionService | `ValidateAction` | Dry run: would the guardrails accept this? |
| | `Arm`, `Disarm`, `Takeoff`, `Goto`, `ExecuteRoute`, `Hold`, `ReturnHome`, `Land`, `Orbit`, `Yaw` | Submit an action and get a receipt at once |
| | `CancelAction` | Brake, then mark the action cancelled |
| | `GetActionStatus` | Current status of one action |
| | `WatchActionStatus` | Status stream. Sends changes, or also every 200 ms if `periodic_updates` is set |

`precision_land` is listed as a capability but marked unsupported. `GetHealth` readiness is advice:
the action path applies the guardrails, not this report.

## Sessions and the control lease

A **session** says who you are. A **control lease** says you may fly. It is a permission that runs
out unless it is renewed. If the client program dies, the lease expires and the safety supervisor
takes over.

- The server allows leases from 250 ms up to 30 s.
- The Python client asks for 30 s and renews every 3 s from a background thread, so a slow model
  does not cause expiry.
- If renewal fails for a temporary network reason, the client retries only while the lease is still
  valid. It never grabs control again by itself.

```mermaid
sequenceDiagram
  participant C as Python client
  participant S as Drone API
  participant A as Authority manager
  participant E as Executor
  C->>S: Connect(client_id)
  S-->>C: session_id
  C->>S: AcquireControl(role, 30000 ms)
  S->>A: check priority
  A-->>C: lease_id and expiry time
  loop every 3 s
    C->>S: RenewControl(lease_id)
    S-->>C: new expiry time
  end
  C->>S: Takeoff(context with session and lease)
  S->>E: submit
  E->>A: is this lease valid?
  E-->>C: receipt (accepted or rejected)
  C->>S: WatchActionStatus(action_id)
  S-->>C: executing, then final state
  C->>S: ReleaseControl, CloseSession
```

A different session can take control only with a **higher** priority role. The same session may
acquire again at any time.

| Role | Priority |
| --- | ---: |
| Safety supervisor | 50 |
| Manual operator | 40 |
| Scripted autonomy | 30 |
| DCM autonomy | 20 |
| Maintainer | 10 |
| Observer | 0 (cannot hold the lease) |

The shipped client always asks for the *scripted autonomy* role, including for model-driven missions.
The client chooses its own role. The server does not check who is entitled to it.

## Actions

Defined in [action.proto](../../proto/icarus/v1/action.proto). How each one moves the aircraft is in
[Flight control](FLIGHT-CONTROL.md).

| Action | Main parameters | Key limits (default policy) | Time limit |
| --- | --- | --- | --- |
| Arm | none | Landed, battery at least 50%, EKF healthy, home known | 45 s |
| Disarm | none | Landed | 10 s |
| Takeoff | `target_altitude_agl_m` | Above 0 up to 30 m, armed and landed | 60 s |
| Goto | `destination`, `acceptance_radius_m`, `heading`, `limits`, `target_source` | Inside 100 m and 30 m fence, speed up to 5 m/s | 120 s per stage |
| Execute route | 1 to 256 `points`, `completion_behavior`, `delegate_to_autopilot` | Every point inside the fence | 120 s per point |
| Hold | optional `duration_ms` | If landed and disarmed: must last 1 ms to 600 s | its duration |
| Return home | `completion_behavior` | Home known | 120 s |
| Land | none | Armed | 90 s |
| Orbit | `center`, `radius_m`, `altitude_m`, `ground_speed_mps`, `clockwise`, `revolutions`, `viewpoints`, `viewpoint_dwell_ms` | Whole circle inside fence, at most 10 turns, at most 24 viewpoints, dwell up to 30 s | 3 × expected time + 30 s (continuous) |
| Yaw | `relative_angle_deg`, `rate_deg_s` | 1 to 360 degrees, 5 to 60 degrees per second, airborne | 2 × expected time + 15 s |

`ActionLimits.execution_timeout_ms` can replace the limit for takeoff, goto, route points and
continuous orbits.

**Heading choices.** *Keep current*, *face path*, *absolute* (0 to 360 degrees) or *face point*.

**Route end choices.** Hold, return home, or land.

Every action carries a **command context**: request ID, idempotency key, vehicle, client, session and
lease IDs, issue and expiry times, and the state sequence number the caller saw. The client sets
expiry 5 s ahead. An **idempotency key** makes a repeat safe: sending the same key again returns the
existing action instead of flying twice.

## Life of an action

```mermaid
stateDiagram-v2
  [*] --> ACTION_STATE_REJECTED: guardrails say no
  [*] --> ACTION_STATE_ACCEPTED: guardrails say yes
  ACTION_STATE_ACCEPTED --> ACTION_STATE_EXECUTING: worker starts it
  ACTION_STATE_ACCEPTED --> ACTION_STATE_CANCELLED: cancelled first
  ACTION_STATE_EXECUTING --> ACTION_STATE_SUCCEEDED: measured completion
  ACTION_STATE_EXECUTING --> ACTION_STATE_CANCELLED: CancelAction
  ACTION_STATE_EXECUTING --> ACTION_STATE_TIMED_OUT: too slow
  ACTION_STATE_EXECUTING --> ACTION_STATE_FAILED: command failed
  ACTION_STATE_EXECUTING --> ACTION_STATE_PREEMPTED: control lost
  ACTION_STATE_EXECUTING --> ACTION_STATE_ABORTED_BY_SAFETY: safety rule
```

The last six names and `REJECTED` are final. A final state never changes. `ACTION_STATE_QUEUED` and
`ACTION_STATE_VALIDATING` exist in the proto and are allowed by the store, but current code never
enters them. The supervisor can also abort an action that is accepted but not yet executing.

Only one unfinished action may exist. A second is rejected with `REASON_CODE_ACTION_CONFLICT`. There
is no queue of future actions for clients to fill.

## Guardrails

Guardrails run once, before an action is accepted. They check in this order:

1. all required IDs are present and the vehicle matches;
2. the control lease is valid;
3. the request has not expired and is not from the future (1 s clock allowance);
4. the server has seen the state the caller used;
5. vehicle state is at most 500 ms old;
6. battery data is valid and at most 5 s old (not required for land, return home, hold or disarm);
7. manual override is not active;
8. airborne actions need an armed aircraft;
9. navigation needs a valid horizontal position;
10. the rules for that specific action.

Goto, route and orbit targets are checked against the fence, measured from **home** and not from
where the EKF happened to start. Terrain-relative altitude is refused, because no terrain height is
measured. Asking for less clearance than the 2.0 m floor is accepted with a warning; the floor
still applies.

## Mission executor

One worker thread takes one action at a time. While it waits it re-checks about every 50 ms:

- Is the action still executing?
- Is state fresh? If not: abort and brake.
- Is the lease still valid, and is there no manual override? If not: preempt and brake.
- Is clearance safe? If not: brake first, then abort.
- Is the physical goal reached?
- Has time run out? If so: timed out, and brake.

**The clearance guard** runs during goto, route, orbit and yaw. It needs a fresh LiDAR map and checks
two things:

1. The nearest obstacle is not inside the floor: 2.0 m, or more if the request asked.
2. The predicted stopping path is not inside the floor. It assumes 1.5 s reaction time plus the map's
   age, then 1.0 m/s² braking.

If an action starts too close already, it may move away but may not get closer (0.25 m noise
allowance).

Takeoff, hold, land and return home are exempt, because stopping near an obstacle is not safer than
finishing them.

**Cancelling** brakes first. The action becomes `CANCELLED` only if ArduPilot confirms BRAKE mode. A hold on the ground
with motors off is cancelled without a mode change.

## Local planner

The planner finds a clear horizontal path for local-NED goto legs.

- It first tries a straight line.
- Otherwise it searches a grid with the A* algorithm: 1 m cells, 8 directions, an 8 m margin around
  start and goal, and at most 40,000 cells.
- It keeps 2.5 m from obstacles. If the caller asks for more, it uses the request plus 0.5 m.
- It only counts LiDAR points within 2 m of the **start** height, so it plans in a flat slice. It does
  not plan over or under things.
- It shortens the result to a few straight lines. The aircraft stops at each corner.

It plans once per leg using the latest scan. It does not replan while moving; the clearance guard
stops the aircraft instead. Geographic destinations (latitude and longitude) and native AUTO routes
skip the planner. The guard still applies to them.

## State engine

The gateway publishes a full state copy after each useful MAVLink message. The state engine gives it
the next sequence number and keeps only the newest. It also marks battery data unavailable when it is
more than 5 s old. Position, altitude, attitude, battery and home carry their own receive times,
because a fresh state does not prove that every sensor is fresh. Fields are in
[state.proto](../../proto/icarus/v1/state.proto).

## Reason codes

Each result has one reason code. "Not produced" means the code exists in the proto but no current C++
code returns it.

| Group | Code (prefix `REASON_CODE_`) | Meaning |
| --- | --- | --- |
| Success | `OK` | No problem |
| Bad request | `INVALID_ARGUMENT` | Missing or impossible value |
| | `UNSUPPORTED` | Not available, for example terrain altitude |
| | `REQUEST_EXPIRED` | Too late, or from the future |
| | `STATE_CHANGED` | State no longer matches; also yaw while landed |
| Control | `CONTROL_LEASE_REQUIRED` | No matching lease |
| | `CONTROL_LEASE_EXPIRED` | Lease ended |
| | `CONTROL_CONFLICT` | Someone of equal or higher priority has control |
| | `MANUAL_OVERRIDE` | ArduPilot left AUTO during a native route. Also meant for a human takeover, but that signal is not connected |
| Vehicle not ready | `STATE_STALE` | State or needed data is missing or old |
| | `NOT_CONNECTED` | No autopilot link |
| | `NOT_LANDED`, `NOT_ARMED`, `ALREADY_ARMED` | Wrong ground or arm state |
| | `BATTERY_BELOW_THRESHOLD` | Battery too low |
| | `ESTIMATOR_UNHEALTHY` | EKF not healthy |
| | `POSITION_UNAVAILABLE` | Position or altitude frame unknown |
| | `HOME_UNAVAILABLE` | Home unknown |
| Limits | `GEOFENCE_VIOLATION` | Too far from home |
| | `ALTITUDE_LIMIT` | Too high, or below home |
| | `SPEED_LIMIT` | Too fast, or yaw rate out of range |
| | `CLEARANCE_VIOLATION` | Too close to an obstacle, or cannot stop in time |
| Action handling | `ACTION_CONFLICT` | Another action is unfinished |
| | `ACTION_NOT_FOUND`, `ACTION_NOT_CANCELLABLE` | Wrong ID, or already finished |
| Execution | `AUTOPILOT_REJECTED` | ArduPilot refused, or the send failed |
| | `AUTOPILOT_TIMEOUT` | ArduPilot did not answer |
| | `COMPLETION_TIMEOUT` | Goal not reached in time, or orbit tracking lost |
| | `SAFETY_INTERVENTION` | A safety rule stopped it |
| Not produced | `PREFLIGHT_CHECK_FAILED`, `MISSION_AUTHORIZATION_REQUIRED`, `INTERNAL_ERROR` | Reserved |

## From a Python call to a gRPC request

The client is `MissionClient` in [run_mission.py](../../scripts/autonomy/run_mission.py).

1. [`scripts/generate-proto`](../../scripts/generate-proto) turns the `.proto` files into matching
   Python and C++ code.
2. `MissionClient` opens a plain gRPC channel and makes a stub (a local stand-in) per service.
3. `connect()` opens a session and checks that required capabilities exist.
4. `acquire()` gets the lease and starts renewal.
5. For each action, `context()` reads fresh state and fills in IDs, times and lease.
6. Calling a stub, for example `action_api.Takeoff(...)`, packs the message and sends it to port 50051.
7. The C++ method wraps it in one `ActionCommand`, checks the session, and submits it.
8. `wait_action()` follows the status stream. If the stream breaks, it asks for the true status. If
   the action is still running it cancels it and confirms the end before any new command.

```mermaid
flowchart LR
  py["Python method"] --> stub["Generated stub"]
  stub --> wire["gRPC message on port 50051"]
  wire --> svc["C++ service method"]
  svc --> cmd["ActionCommand"]
  cmd --> sub["Executor: validate and store"]
  sub --> rec["Receipt back to Python"]
```

## Limits

- **No encryption or login.** It uses insecure gRPC credentials. The default address is reachable
  only from the same computer. Do not expose it.
- **One vehicle**, named `icarus-01`.
- **Memory only.** Actions, sessions and events are lost on restart. Sessions and actions are never
  trimmed while running. Events are capped at 1,000.
- Climb and descent limits in a request are checked but not sent to ArduPilot. ArduPilot's own
  parameters set those speeds. `TakeoffRequest.heading` is also not used.
- `RETURN_COMPLETION_BEHAVIOR_HOLD_AT_HOME` flies to the stored home position itself, so its altitude
  is home ground level. It should not be used as an airborne hold; no test of it was found.
  The model can ask for it with `return_home` and `land_at_home: false`.
- `mission_authorization_id` is carried but not enforced.
- Clock times must agree between client and server. Both run on one computer today.
