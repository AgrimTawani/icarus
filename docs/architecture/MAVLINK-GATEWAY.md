# MAVLink gateway

The MAVLink gateway is the part of the Drone API that talks to the autopilot. It turns typed calls
such as "take off to 5 m" into autopilot messages. It turns incoming messages into one vehicle state.

Source: [mavlink_gateway.cpp](../../cpp/mavlink_gateway/mavlink_gateway.cpp) and
[mavlink_gateway.hpp](../../cpp/mavlink_gateway/mavlink_gateway.hpp).

Everything here is simulation only.

## What MAVLink is

MAVLink is a compact message format used by many drones. Each message has an ID, a sender and fixed
fields. Some messages are telemetry (measurements). Others are commands. A **heartbeat** is a small
message sent regularly to say "I am still here".

ArduPilot is the autopilot: the software that keeps the aircraft stable. In simulation it runs as
SITL (software in the loop), an ordinary program on the same computer.

## Why one gateway owns the link

- **One writer.** Two programs sending movement commands could fight each other.
- **One check point.** Commands reach the gateway after the guardrails, from a cancel
  request (which checks only the lease), or from the supervisor.
- **One translation.** The rest of Icarus never handles MAVLink units or special values.

This is a design rule, not a lock. Another program that can reach ArduPilot could still send
commands. The manual-control script uses the same TCP endpoint and needs to be used instead of the
Drone API, not beside it. The Gazebo sensor bridge uses a separate link for sensor input only.

```mermaid
flowchart LR
  exec["Mission executor"] --> gw["MAVLink gateway"]
  sup["Safety supervisor"] --> gw
  gw -->|"TCP 5760"| ap["ArduPilot SITL"]
  ap -->|telemetry| gw
  gw --> state["State engine"]
  gw --> events["Event stream"]
  sensors["Gazebo sensor bridge"] -->|"UDP 14562, sensor data only"| ap
```

## Connection

| Item | Value |
| --- | --- |
| Transport | TCP (a reliable network stream), IPv4, client side |
| Default address | `127.0.0.1:5760` |
| Our system ID | 255 |
| Our component ID | Mission Planner's ID (`MAV_COMP_ID_MISSIONPLANNER`) |
| Target | First autopilot heartbeat heard from component 1 |
| Ready when | Heartbeat, global position and local position have all arrived (45 s limit at startup) |

Gazebo's ArduPilot listens on its first serial port. AirSim's launcher puts port 5760 on its second.
Both look the same to the gateway.

## Threads

| Thread | Work |
| --- | --- |
| Reader | Reads bytes, decodes messages, updates state, wakes waiting commands |
| Heartbeat | Sends a ground-station heartbeat every 500 ms |
| Caller threads | Executor, supervisor and cancel requests send commands and wait for answers |

A lock makes sure two messages are never mixed on the wire.

## Requested message rates

Sent once, when the first autopilot heartbeat arrives.

| Request | Rate |
| --- | --- |
| All standard streams (`REQUEST_DATA_STREAM`, all) | 20 per second |
| `LOCAL_POSITION_NED` | every 200 ms (5 per second) |
| `EXTENDED_SYS_STATE` | every 200 ms |
| `DISTANCE_SENSOR`, `OPTICAL_FLOW`, `SCALED_PRESSURE` | every 200 ms |
| `GPS_GLOBAL_ORIGIN` | every 1 s |
| `HOME_POSITION` | once, and again when the EKF origin moves |

These are requests. The actual rate depends on ArduPilot. The later, specific interval for a message
is sent after the general 20 per second request. Delivered rates are not asserted here.

## Messages received

EKF means extended Kalman filter: ArduPilot's combined estimate of position and motion.

| Message | State it feeds |
| --- | --- |
| `HEARTBEAT` | Armed flag, flight mode, target ID. Messages from ground stations are ignored |
| `GLOBAL_POSITION_INT` | Latitude, longitude, altitude, height above home, velocity, ground speed |
| `ATTITUDE` | Roll, pitch, yaw |
| `LOCAL_POSITION_NED` | North, east, down position |
| `DISTANCE_SENSOR` | Downward range only. Other directions are ignored |
| `OPTICAL_FLOW` | Flow velocity and quality |
| `SCALED_PRESSURE` | Air pressure |
| `SYS_STATUS` | Battery voltage, current and percentage |
| `GPS_RAW_INT` | Receiver fix and satellite count, as diagnostics only |
| `EKF_STATUS_REPORT` | Whether attitude and position can be trusted |
| `GPS_GLOBAL_ORIGIN` | EKF origin. A change renames the local frame and clears local positions |
| `HOME_POSITION` | Home as latitude/longitude and as local position |
| `EXTENDED_SYS_STATE` | Landed or airborne |
| `MISSION_REQUEST_INT`, `MISSION_REQUEST` | Which route item ArduPilot wants next during upload |
| `MISSION_ACK` | Route upload accepted or refused |
| `MISSION_CURRENT`, `MISSION_ITEM_REACHED` | Route progress |
| `COMMAND_ACK` | Answer to a command |
| `STATUSTEXT` | Event shown to clients as `AUTOPILOT_STATUS` |

Three details matter:

- **GPS fix is not position health.** Only `EKF_STATUS_REPORT` sets position validity.
- **Unknown battery stays unknown.** MAVLink uses special values for "not measured". If voltage,
  current or percentage is unknown, the battery is marked unavailable.
- **Any message refreshes state age.** The overall `observed_at` time moves with every valid message,
  not just heartbeats. Positions and battery have their own times, checked separately where needed.

## Messages sent

| Message or command | Caused by |
| --- | --- |
| `HEARTBEAT` | Always, every 500 ms |
| `SET_MODE` GUIDED (4) | Arm, takeoff, goto, orbit, yaw, guided routes |
| `SET_MODE` AUTO (3) | Native routes |
| `SET_MODE` BRAKE (17) | Hold, cancel, aborts, timeouts, supervisor hold, route end |
| `SET_MODE` RTL (6) | Return home, route end, supervisor |
| `SET_MODE` LAND (9) | Land, route end, supervisor |
| `MAV_CMD_COMPONENT_ARM_DISARM` | Arm, disarm |
| `MAV_CMD_NAV_TAKEOFF` | Takeoff |
| `MAV_CMD_CONDITION_YAW` | Yaw (relative), headings (absolute, 30 degrees per second) |
| `MAV_CMD_DO_CHANGE_SPEED` | Before each navigation leg |
| `SET_POSITION_TARGET_LOCAL_NED` | Goto, planner corners; continuous orbit (position plus velocity) |
| `SET_POSITION_TARGET_GLOBAL_INT` | Latitude/longitude targets |
| `MISSION_COUNT`, `MISSION_ITEM_INT`, `MISSION_ACK` (error only) | Native route upload |
| `MISSION_SET_CURRENT` | Native route: choose the next item |
| `REQUEST_DATA_STREAM`, `MAV_CMD_SET_MESSAGE_INTERVAL`, `MAV_CMD_REQUEST_MESSAGE` | Connection setup |

Native routes store only position items: waypoint (16) and unlimited loiter (17). The gateway never
changes ArduPilot parameters.

## Answers and time limits

| Request | Proof of success | Limit |
| --- | --- | --- |
| Command (`COMMAND_LONG`) | `COMMAND_ACK` accepted or in progress | 2 s, sent at most twice |
| Mode change | Heartbeat shows the new mode | 10 s, sent once |
| Route upload | Every item requested, then final `MISSION_ACK` | 10 s by default, resend every 500 ms |
| Choose route item | `MISSION_CURRENT` shows it | 2 s |
| Position target | None: MAVLink has no answer for it | The executor watches measured movement |

An acknowledgement only means "I will try". Success always comes from later measurements. See
[Flight control](FLIGHT-CONTROL.md).

**Mode generations.** Each mode change gets a number. If a newer change happens, or ArduPilot is seen
in a mode nobody here asked for, older waits stop with "superseded". This stops a late route step from
overwriting a newer brake.

```mermaid
sequenceDiagram
  participant E as Executor
  participant G as Gateway
  participant A as ArduPilot
  E->>G: SetMode(GUIDED)
  G->>A: SET_MODE
  A-->>G: HEARTBEAT shows GUIDED
  G-->>E: confirmed
  E->>G: SetGroundSpeed(3 m/s)
  G->>A: DO_CHANGE_SPEED
  A-->>G: COMMAND_ACK
  G-->>E: accepted
  E->>G: GotoLocal(target)
  G->>A: SET_POSITION_TARGET_LOCAL_NED
  Note over E,A: no reply, so watch position
```

## When the link fails

- **Socket closes.** The reader stops and the gateway reports "not connected". The supervisor sees
  this at once. Brake commands cannot be sent on a closed link.
- **Socket stays open but goes silent.** State becomes older than 500 ms and is treated as stale.
- **Reconnection is not automatic.** `Connect` can be called again safely, and a test covers that, but
  the main program calls it only once. After a closed link, restart the Drone API.
- **ArduPilot's side.** It stops hearing our heartbeat and may run its own failsafe. See
  [Safety](SAFETY.md).

Simulation tests can inject loss or delay. Options exist in
[main.cpp](../../cpp/drone_api/main.cpp) and are used by the `mavlink_loss` and `mavlink_delay`
scenarios. A third option replaces the battery percentage; the AirSim launcher sets it to 100.

## Not ready for real hardware

| Missing | Why it matters |
| --- | --- |
| Serial and UDP links | Only TCP exists. A real flight controller normally uses serial |
| Automatic reconnection | A brief disconnect needs a restart |
| Message signing | Commands are not authenticated |
| Link quality | Packet loss and round-trip time are not measured |
| True heartbeat age | Always written as 0. The policy's `mavlink_heartbeat_timeout_ms` is not used |
| Other autopilots | Mode numbers and behaviour are ArduCopter only |
| Multiple vehicles | One target only |
| Manual-takeover signal | Nothing sets `manual_override_active` |
| Flight-phase detail | Only disarmed, armed on ground and airborne are reported |
| ACK matching | Matched by command number only, and the newest answer overwrites the last |

Unit tests for this part: [lifecycle](../../tests/unit/cpp/mavlink_gateway_lifecycle_tests.cpp) and
[mission transfer](../../tests/unit/cpp/mavlink_mission_tests.cpp). They use local test peers, not
hardware.
