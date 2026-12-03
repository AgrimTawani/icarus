# Safety

Safety in Icarus does not depend on the language model being right. Several separate layers can refuse,
stop, bring home or land the aircraft. They use fixed rules.

**Nothing here is approved for real flight.** All of it is simulation only. This page also lists the
gaps, because they matter as much as the protections.

The rule behind it is [ADR-0001](ADR-0001-SAFETY-AUTHORITY.md). An ADR (architecture decision record)
is a short note explaining a design choice.

## Words used here

| Word | Meaning |
| --- | --- |
| BRAKE | Stop and hold |
| RTL | Return to launch: fly home and land |
| LAND | Descend here |
| Failsafe | A fixed reaction to a problem |
| Lease | Timed permission to control the aircraft |
| DCM | Decision and Control Model: the Python mission loop and the model it asks |
| EKF | Extended Kalman filter: ArduPilot's combined position estimate |
| LiDAR | Laser distance sensor |

## Order of authority

```mermaid
flowchart TD
  ap["1. ArduPilot: stability and its own failsafes"] --> sup["2. Safety supervisor"]
  sup --> guard["3. Guardrails and executor checks"]
  guard --> op["4. Operator safety words"]
  op --> dcm["5. Model: suggests actions"]
```

Higher layers can overrule lower ones.

- ArduPilot always has the last word on the motors.
- The supervisor bypasses the action queue and commands a mode directly.
- The operator's `/hold`, `/land`, `/rtl` and `/abort` do **not** need the model. They still pass
  through the Drone API, so the layers above can refuse them.
- The intended rule is that a human pilot has priority. **The software signal for this is not
  connected.** See [gaps](#known-gaps).

## The layers

| Layer | What it can do | Runs in | Source |
| --- | --- | --- | --- |
| Tool checks | Refuse badly formed model calls | Python | [DCM](DCM.md) |
| Guardrails | Refuse an action before it starts | Drone API | [guardrails.cpp](../../cpp/guardrails/guardrails.cpp) |
| Executor checks | Brake and end the running action | Drone API | [action_executor.cpp](../../cpp/mission_executor/action_executor.cpp) |
| Local planner | Avoid a path that is too close, or refuse | Drone API | [local_planner.cpp](../../cpp/local_planner/local_planner.cpp) |
| Safety supervisor | Brake, RTL or land, even with no action running | Drone API, own thread | [safety_supervisor.cpp](../../cpp/safety_supervisor/safety_supervisor.cpp) |
| ArduPilot failsafes | RTL, land or disarm by its own settings | Autopilot | [Gazebo parameters](../../simulation/parameters/mark4_v2_base.parm) |

The supervisor is a separate thread, **not a separate program**. If the Drone API process dies, all
of its layers die together. Only ArduPilot is left.

## Trigger and response

The policy file is [config/safety/v1.yaml](../../config/safety/v1.yaml).

### Before an action starts (guardrails refuse it)

| Trigger | Value |
| --- | --- |
| Too high | Above 30 m over home |
| Too far | More than 100 m from home |
| Runtime target too far | Same 100 m (no tighter value is set) |
| Too fast | Above 5.0 m/s |
| Climb request | Above 2.5 m/s |
| Descent request | Above 1.5 m/s |
| Battery too low to arm | Below 50% |
| Battery data too old | Over 5 s (land, RTL, hold and disarm allowed) |
| Vehicle state too old | Over 500 ms |
| Yaw rate out of range | Outside 5 to 60 degrees per second |
| No lease, expired request, missing home or position | Refused |

### While an action runs (executor)

| Trigger | Value | Response |
| --- | --- | --- |
| State stale | 500 ms | Abort and BRAKE |
| Lease gone or manual override | at once | Preempt and BRAKE |
| Obstacle inside floor (goto, route, orbit, yaw) | 2.0 m, or the larger requested value | BRAKE, then abort |
| Cannot stop in time (same actions) | 1.5 s reaction plus map age, then 1.0 m/s² braking | BRAKE, then abort |
| LiDAR map stale (same actions) | 750 ms | BRAKE, then abort |
| Action too slow | Action's time limit | Timed out and BRAKE |
| Orbit drifts | 1.0 m radius, 0.75 m height, 20 degrees, over 2 s | Fail and BRAKE |
| Landed but tipped over | Tilt above 30 degrees | Fail: abnormal landing |

### Any time the aircraft is armed (supervisor)

The supervisor wakes every 100 ms. It takes the **first** matching row.

| Order | Trigger | Value | Response |
| ---: | --- | --- | --- |
| 1 | Manual override | signal is set | Abort the action and do nothing else |
| 2 | Link down or state stale | 500 ms | BRAKE |
| | still true | 5.0 s | RTL, if connected |
| 3 | No control lease | at once on expiry | BRAKE |
| | still true | 5.0 s | RTL |
| 4 | LiDAR map stale | 750 ms | BRAKE (not during Land) |
| 5 | Obstacle ahead | 2.5 m or less, within 50 degrees either side of nose | BRAKE (not during Land or Return home). Only the single nearest point is tested |
| 6 | Battery data missing | 5 s old | BRAKE (not during Land or Return home) |
| 7 | Battery critical | 20% or less | LAND |
| 8 | Battery low | 30% or less | RTL |
| 9 | Home unknown | at once | BRAKE (not during Land or Return home) |
| 10 | Outside fence | More than 100 m horizontally from home | RTL (not during Land or Return home) |

It ends any unfinished action when it responds. It commands a mode once when the response **changes**,
not repeatedly.

```mermaid
flowchart TD
  start["Every 100 ms, if armed"] --> stale{"Link or state bad?"}
  stale -->|yes| hold["BRAKE, then RTL after 5 s"]
  stale -->|no| lease{"Lease valid?"}
  lease -->|no| hold
  lease -->|yes| eyes{"LiDAR fresh and path ahead safe?"}
  eyes -->|no| brake["BRAKE"]
  eyes -->|yes| batt{"Battery?"}
  batt -->|"unknown"| brake
  batt -->|"20% or less"| land["LAND"]
  batt -->|"30% or less"| rtl["RTL"]
  batt -->|"fine"| fence{"Home known and inside fence?"}
  fence -->|"home unknown"| brake
  fence -->|"outside"| rtl
  fence -->|"yes"| ok["No action"]
```

### ArduPilot's own failsafes

| Failsafe | Gazebo profile | AirSim profile |
| --- | --- | --- |
| Ground-station heartbeat lost | LAND after 5 s | Not enabled by the project |
| Fence | 30 m high, 100 m radius: RTL, or LAND if RTL fails | Not enabled by the project |
| Radio-control loss | Off | Set by ArduPilot's default file |
| Battery | Project sets no battery failsafe action | Same |
| Bad EKF | ArduPilot default is land | ArduPilot default is land |

ArduPilot details come from the pinned source and startup files. They were not flight-tested for this
page. The first two AirSim entries follow from ArduPilot defaults, where both are off.

## What happens if something is lost

| What is lost | What happens |
| --- | --- |
| **Model** (slow, hangs or bad answer) | The running action keeps its own checks. The lease is renewed by a separate thread. With no new action, the aircraft stays where the last one left it. On an error the DCM asks for hold. Leaving normally or with Ctrl+C makes it try RTL, then land. Killing it counts as a crash |
| **Network to a cloud model** | Same as model loss. Flight commands do not cross the internet. With a local model, no internet is needed |
| **DCM program** (crash) | Lease expires within at most 30 s. An action may continue until then, with all other checks active. Then BRAKE, and RTL 5 s later |
| **Operator console** | It is part of the DCM program. If the program dies: as above. If only Ctrl+C is pressed: it tries to return home before exit |
| **LiDAR** | Motion stops with BRAKE. Land may continue. There is no later automatic RTL or landing for LiDAR loss |
| **Camera or YOLO** | Guardrails do not use them. The mission may be unable to find its target |
| **MAVLink goes silent** | After 500 ms: abort and try BRAKE. After 5 s: try RTL. ArduPilot may also act by itself |
| **MAVLink closes** | Same detection, but commands cannot be sent and the gateway does not reconnect. ArduPilot's failsafe decides. In AirSim the heartbeat failsafe is off, so it may keep its last target |
| **Drone API process** | Guardrails, executor and supervisor all stop. ArduPilot continues its last mode until its heartbeat failsafe. Gazebo: LAND after 5 s. AirSim: no project failsafe |
| **Whole computer** | In simulation everything is on one computer, so this cannot be tested as a real case |

```mermaid
sequenceDiagram
  participant D as DCM
  participant S as Supervisor
  participant A as ArduPilot
  D->>D: program crashes
  Note over S: lease runs out (at most 30 s later)
  S->>A: BRAKE
  Note over S: 5 s pass
  S->>A: RTL
  A->>A: flies home and lands
```

## What the model may and may not do

| May | May not |
| --- | --- |
| Choose from a fixed list of tools | Send motor, tilt or MAVLink commands |
| Give target, speed and distance values | Raise any limit. Out-of-range values are refused |
| Ask for more obstacle clearance | Lower the 2.0 m floor |
| Use `cancel`, which today just holds: the action ID it needs is never filled in | Skip guardrails, executor checks or supervisor |
| Report mission success | Prove it. Reports are marked as not independently verified |

This holds for both cloud (`--runtime cloud`) and local (`--runtime local`) models. Both take the same
path to the Drone API.

## Config values with no effect

These lines are in the policy file, but no C++ code reads them. Changing them changes nothing.

| Setting | What really happens |
| --- | --- |
| `geofence.action_on_breach` | RTL is fixed in code |
| `state_health.mavlink_heartbeat_timeout_ms` | State age (500 ms) is used |
| `state_health.require_attitude`, `require_altitude` | Not read |
| `perception.failure_action` | BRAKE is fixed in code |
| `command.*` | Fixed in code: two sends, 2 s each |
| `failure_actions.mavlink_loss: rtl` | BRAKE, then RTL only if still connected |
| `failure_actions.companion_computer_loss: rtl` | Gazebo's ArduPilot setting is LAND |
| `failure_actions.dcm_timeout`, `dcm_invalid_output`, `state_stale`, `critical_sensor_failure` | Not read by C++ |
| `manual_override.*` | Only one key is loaded, and nothing uses it |
| `simulation.*` | Not read by C++. The 70% motor limit is in the Gazebo plugin |

## Known gaps

Found by reading the code. Not all have been tried in simulation.

1. **Manual override is never set.** Checks exist, but no code sets `manual_override_active`. If a
   pilot changes mode, ordinary goto actions do not notice and may set GUIDED again. Only native AUTO
   routes detect leaving AUTO.
2. **`geofence_breached` is never set.** The supervisor calculates the fence itself.
3. **Supervisor checks distance only, not height.** Height is checked when a request is made, and by
   ArduPilot's fence in Gazebo.
4. **Low battery can be overridden by a new action.** The supervisor commands RTL once. Guardrails
   check charge only for arming, so a later goto at 25% could be accepted and leave RTL. The supervisor
   would not repeat RTL while its response is unchanged.
5. **First match wins.** A LiDAR or obstacle brake hides low battery and fence checks while it lasts.
6. **Return home can be braked by stale LiDAR**, because only Land is exempt. A route that ends in RTL
   or LAND is not exempt either. RTL the supervisor commands for low battery or the fence has no
   action behind it, so an obstacle ahead can also brake it. After lease loss or stale state, the LiDAR
   and obstacle rows are not reached.
7. **Slow reaction when ArduPilot is silent.** A mode change may wait 10 s. The supervisor thread waits
   with it, so the 5 s RTL step can be late.
8. **Same-response changes are not re-sent.** One BRAKE reason turning into another BRAKE reason sends
   no new command and does not abort a new action by itself.
9. **No reconnection** after the link closes, and no automatic landing after long LiDAR loss.
10. **2D obstacle checks.** LiDAR points more than 1 m above, or more than 0.05 m below, the aircraft
    height are left out of the collision map. Takeoff and landing have no Icarus downward obstacle
    check.
11. **No Icarus obstacle avoidance on RTL or AUTO paths.** AUTO routes still get the clearance brake.
12. **AirSim has fewer backups.** No project heartbeat failsafe or fence, and battery is fixed at 100%.
    AirSim results say nothing about low battery.
13. **No encryption or login.** Any program on the same computer can connect and choose its own role.
14. **Braking numbers are provisional.** They come from the simulator and must be measured again for
    any real aircraft.
15. **Only the nearest obstacle is tested.** If the nearest point is behind, the supervisor misses another
    one ahead. The executor's clearance check looks in all directions.
16. **Return home without landing goes to ground height.** The model can ask for `land_at_home: false`.
    See [Drone API limits](DRONE-API.md#limits).
17. **LiDAR age is arrival time.** Both adapters stamp a scan when they read it. If AirSim repeats an old
    scan it looks fresh. A scan with no points counts as clear.
18. **AirSim turns off ArduPilot's crash check** (`FS_CRASH_CHECK 0` in its default file).

## What has been tested

| Evidence | What it covers |
| --- | --- |
| [phase8_core_tests.cpp](../../tests/unit/cpp/phase8_core_tests.cpp) | Guardrails, stale state, LiDAR loss, lease loss, clearance, battery data, home fence, landing checks |
| [native_route_tests.cpp](../../tests/unit/cpp/native_route_tests.cpp), [mavlink_mission_tests.cpp](../../tests/unit/cpp/mavlink_mission_tests.cpp) | Native routes |
| [phase9_perception_tests.cpp](../../tests/unit/cpp/phase9_perception_tests.cpp) | LiDAR map and planner |
| [Phase 9 acceptance](../simulation/PHASE-9-ACCEPTANCE.md) | Recorded Gazebo LiDAR dropout: abort and BRAKE |
| `scripts/test-phase12-low-battery`, `scripts/test-phase12-dcm-timeout` | Simulator checks you can run |
| `mavlink_loss`, `mavlink_delay` scenarios | Simulated link faults |

The tests were not re-run to write this page. Real sensors, radios, motors, wind limits, people nearby
and a real pilot takeover have **not** been tested.

## Related pages

[Drone API](DRONE-API.md) · [MAVLink gateway](MAVLINK-GATEWAY.md) · [Flight control](FLIGHT-CONTROL.md) ·
[ADR-0002](ADR-0002-SIMULATION-REAL-PARITY.md)
