# Flight control

This page explains how an accepted action becomes motion.

**The short version:** Icarus says *where to go*. ArduPilot works out *how to tilt and spin the motors*.
Icarus never sends motor commands.

Everything here is simulation only. ArduPilot details below were read from the pinned source,
ArduCopter 4.8.0-dev, revision `14c871f2`, recorded in
[the dependency list](../../config/dependencies/third_party.lock.json).

## Words used here

| Word | Meaning |
| --- | --- |
| Setpoint | A target sent to a controller |
| Loop | Measure, compare with target, correct, repeat |
| Roll, pitch, yaw | Tilt sideways, tilt forward/back, turn left/right |
| SITL | Software in the loop: ArduPilot running as a program with simulated sensors |
| EKF | Extended Kalman filter: combines sensors into one best estimate |
| PWM | Pulse width modulation: the usual motor signal, here 1000 to 2000 |
| IMU | Inertial measurement unit: senses rotation and acceleration |

## Who does what

```mermaid
flowchart TD
  act["Accepted action"] --> ex["Icarus: mission executor"]
  ex --> gw["Icarus: MAVLink gateway"]
  gw -->|"mode and target"| pos["ArduPilot: position loop"]
  pos --> vel["ArduPilot: velocity and acceleration loop"]
  vel --> att["ArduPilot: attitude loop"]
  att --> rate["ArduPilot: rate loop"]
  rate --> mix["ArduPilot: motor mixer"]
  mix --> mot["Simulated motors"]
  mot --> body["Simulated aircraft"]
  body -->|sensors| ekf["ArduPilot: EKF"]
  ekf --> pos
  ekf -->|telemetry| gw
```

## ArduPilot's job: the nested loops

Each loop gives the next one its target. Inner loops react fastest.

```mermaid
flowchart LR
  subgraph outer["Position: where?"]
    subgraph mid["Velocity: how fast?"]
      subgraph inner["Attitude: what tilt?"]
        rate["Rate: how fast to rotate?"]
      end
    end
  end
  rate --> mixer["Mixer: share between 4 motors"]
```

| Loop | Question | Output |
| --- | --- | --- |
| Position | How far from the target? | Wanted velocity |
| Velocity and acceleration | Is speed right? | Wanted thrust direction, meaning tilt and lift |
| Attitude | Is tilt right? | Wanted rotation speed |
| Rate | Is rotation right? | Roll, pitch, yaw and throttle effort |
| Mixer | How to share it? | One output per motor |

In this source, the rate controller, motor output, attitude estimate and flight mode update are
"fast tasks", run every main loop. The default main loop is 400 per second. AirSim's parameter file
sets 150. Icarus does none of this work.

Gazebo's tuning is in [mark4_v2_base.parm](../../simulation/parameters/mark4_v2_base.parm), including
a 30 degree maximum lean and a quad-X frame.

## Modes Icarus uses

| Mode | Number | Meaning | Used for |
| --- | ---: | --- | --- |
| GUIDED | 4 | Follow live targets | Arm, takeoff, goto, orbit, yaw |
| AUTO | 3 | Follow a stored route | Native routes |
| RTL | 6 | Return to launch | Return home, failsafe |
| LAND | 9 | Descend here | Land, critical battery |
| BRAKE | 17 | Stop and stay stopped | Hold, cancel, abort |

## Each action, step by step

Code: [action_executor.cpp](../../cpp/mission_executor/action_executor.cpp).

```mermaid
sequenceDiagram
  participant E as Executor
  participant G as Gateway
  participant A as ArduPilot
  E->>G: GUIDED mode
  G->>A: SET_MODE, wait for heartbeat
  E->>G: current position as first target
  G->>A: position target (no movement)
  E->>G: speed
  G->>A: DO_CHANGE_SPEED, wait for ACK
  E->>E: plan around obstacles
  E->>G: each path corner
  G->>A: position target
  loop about every 50 ms
    E->>E: check state, lease, clearance, arrival
  end
```

### Takeoff
1. Set GUIDED.
2. Send `NAV_TAKEOFF` with the height.
3. ArduPilot climbs.
4. Done when height above home reaches 95% of target. There is no "settled" check here.

### Goto
1. Set GUIDED.
2. Send the current position as the target. ArduPilot's first target resets its speed, so this makes
   the next speed command stick.
3. Set speed: the request, or 3 m/s by default, capped at 5 m/s.
4. Plan a path (local targets with LiDAR only).
5. Send one position target per corner. At a detour corner, wait until within 0.25 m and nearly still.
6. Apply the heading, within 5 degrees.
7. Done when inside the acceptance radius, with horizontal and vertical speed at most 0.35 m/s, for
   500 ms.

### Route
There are two ways to fly a route.

**Guided route:** each point is flown as a goto leg. Holds settle first. `fly_through` is not used
here. The leg itself ends on reaching the radius.

**Native route** (`delegate_to_autopilot`): the one the DCM uses.
1. Convert points to latitude and longitude from one measured position.
2. Upload them as a stored mission. Uploading does not start movement.
3. Select a stationary first item, then enter AUTO.
4. Set speed, then advance to each point.
5. Fly-through points need both a measured pass and ArduPilot's "reached" message.
6. Stop points need position, speed at most 0.35 m/s, heading, and at least 500 ms of fresh samples.
7. Finish in BRAKE, RTL or LAND.

Native routes do not use the Icarus planner. They still have the clearance guard. If ArduPilot leaves
AUTO, the action is preempted.

### Yaw
1. Refuse if landed.
2. Set GUIDED and send a relative `CONDITION_YAW` with a signed direction.
3. Add up measured rotation from each new attitude sample.
4. Done when the total and the end heading are within 5 degrees (or a quarter of a small request),
   rotation is at most 5 degrees per second, for 300 ms.

This is why a full 360 degree scan is not mistaken for "already there".

### Orbit
Local orbits without viewpoints are **continuous**:
1. Fly to the nearest point of the circle and settle.
2. About 20 times per second, send position plus velocity around the circle.
3. Accelerate at no more than 0.5 m/s². Slow the target if the aircraft falls behind.
4. Fail if radius error exceeds 1.0 m, height error 0.75 m, or heading error 20 degrees, for more
   than 2 s.
5. Done when the **measured** sweep is complete and the aircraft is settled for 500 ms.
6. Send a final plain position target, removing the velocity part.

Orbits with viewpoints, or with a latitude/longitude center, fly a polygon: 24 segments per turn, or
slightly more so viewpoints land exactly. The aircraft settles at every corner.

### Hold
Set BRAKE, then wait. If landed and disarmed, nothing is sent: it just waits. ArduPilot slows using
a 7.5 m/s² BRAKE limit in its source. Icarus assumes only 1.0 m/s² when predicting stopping distance.

### Return home
Set RTL. ArduPilot picks the path and lands. The Gazebo profile sets an RTL height of 10 m. AirSim's
quad default file sets 25 m. Icarus does not plan this path around obstacles. Return home that
"holds" instead sends a goto to the stored home position; see
[Drone API limits](DRONE-API.md#limits).

### Land
Set LAND. ArduPilot descends. Return home and land finish only when landed, disarmed, upright
(30 degree limit), slow (at most 0.35 m/s) and settled for 1 s. A disarmed tipped-over aircraft is
reported as failed.

## Rates

| Thing | Rate |
| --- | --- |
| Goto target | Once per path corner |
| Orbit target | One per executor check: roughly 20 per second at most |
| Executor checks | Every 50 ms plus work time |
| Supervisor checks | Every 100 ms when not waiting on a command |
| Our heartbeat | Every 500 ms |
| ArduPilot main loop | 400 per second by default; 150 in AirSim |

If orbit targets stop arriving, this ArduPilot source zeroes the velocity part after 3 s by default
(`GUID_TIMEOUT`).

## Frames and units

| Item | Rule |
| --- | --- |
| Local position | NED (north, east, down) in metres. 5 m up is about `down = -5` |
| Yaw | 0 is north, 90 is east, clockwise positive |
| Angles | Radians in state, degrees in action requests |
| Latitude/longitude on the wire | Integer, degrees × 10,000,000 |
| Gazebo world | East, north, up |
| Gazebo body | Forward, left, up |
| ArduPilot body | Forward, right, down |

Altitude needs care, because "zero" differs:

| Reference | Zero is |
| --- | --- |
| Above home | Where home was set |
| AMSL (above mean sea level) | Sea level |
| Local down | The EKF origin, which may not be home |
| Above terrain | **Not supported** |

Targets given above home are converted using the measured home position. Without a trustworthy
conversion, the action is refused. Takeoff's field says "AGL" (above ground level), but completion is
measured as height above home.

More detail: [coordinate frames](../simulation/COORDINATE-FRAMES.md).

## Sensor fusion in simulation

ArduPilot's EKF combines sensors. The Gazebo profile
([gazebo_sensors.parm](../../simulation/parameters/gazebo_sensors.parm)) sets:

| Need | Source |
| --- | --- |
| Horizontal position | GPS |
| Horizontal velocity | GPS, plus optical flow from the second source set |
| Height | Barometer (air pressure) |
| Vertical velocity | GPS |
| Yaw | Compass |
| Rotation, acceleration | IMU |
| Downward range | Available for terrain and landing. Not the main height source |

The [sensor bridge](../../scripts/simulation/autopilot_sensor_bridge.py) feeds LiDAR proximity, range and
flow into ArduPilot over UDP 14562. It sends no flight commands. Old or repeated samples are dropped.
At startup, while disarmed, it aligns ArduPilot's battery counter once.

ArduPilot's own proximity avoidance is enabled in this profile. In this source, its GUIDED-mode check
is in the velocity-only controller. Icarus sends position, or position plus velocity, so do not count
on it. Its effect on Icarus flights was not tested here.

In AirSim, sensor values come from AirSim. Its parameter file does not set up this flow and range
fusion.

## Gazebo motor path

```mermaid
flowchart LR
  ap["ArduPilot SITL"] -->|"UDP 9002, motor outputs"| plug["ArduPilot Gazebo plugin"]
  plug -->|"0 to 1 per motor"| bridge["MotorBridge"]
  bridge -->|"rotor speed"| model["Gazebo motor model"]
  model -->|"thrust and torque"| body["Simulated aircraft"]
  body -->|"IMU and pose"| plug
  plug -->|"sensor state"| ap
```

[MotorBridge](../../simulation/plugins/MotorBridge.cc) does three things:

- limits each command to 0 to 70%;
- converts it to thrust with a small table (40% gives 0.761 kgf, 70% gives 2.451 kgf per motor), then
  to rotor speed;
- sets a motor to zero if no command arrives for 0.25 s of simulated time.

The motor model adds lag: 0.040 s speeding up, 0.080 s slowing down. The plugin runs in lock-step with
ArduPilot, using 1 ms physics steps. Other plugins add
[wind](../../simulation/plugins/TurbulentAtmosphere.cc) and
[battery load](../../simulation/plugins/BatteryLoad.cc). Model:
[model.sdf](../../simulation/models/akshu_compact_sitl/model.sdf).

The thrust table and stopping numbers are provisional. They are not measurements of a real aircraft.

## AirSim motor path

ArduPilot runs its `airsim-copter` model. It sends motor PWM values by UDP to AirSim (port 9002) and
receives sensors (port 9003). AirSim's own physics turns them into motion.
[MotorBridge](../../simulation/plugins/MotorBridge.cc) is **not** used.

| | Gazebo | AirSim |
| --- | --- | --- |
| Motor physics | MotorBridge and Gazebo motor model | AirSim |
| Startup files | [base](../../simulation/parameters/mark4_v2_base.parm), [sensors](../../simulation/parameters/gazebo_sensors.parm) | ArduPilot defaults plus [icarus-sitl.parm](../../config/simulation/airsim/icarus-sitl.parm) |
| Vehicle | Icarus model | Generic, or Icarus7 with [its tuning](../../config/simulation/airsim/icarus7-sitl.parm) |
| ArduPilot pre-arm checks | All | GPS-lock check skipped |
| Battery percentage | From ArduPilot telemetry | Fixed at 100% by the launcher |

## Limits

- No real motors or flight controller have been used with this stack.
- Vertical speeds come from ArduPilot parameters, not action requests.
- BRAKE stops movement. It does not choose a safe place.
- RTL and LAND paths are not planned around obstacles by Icarus.
- The planner works in one flat height slice.
- Mode changes can wait up to 10 s, so a chain of commands can be slow when ArduPilot does not answer.
