# Coordinate frames and units

Every position, sensor and motor in Icarus has a declared frame. This page defines them.

## Units

Use SI units: metres, seconds, kilograms, radians, newtons, volts, amperes, joules. Degrees appear only in fields whose name ends in `_deg`.

## Frames

| Frame | X | Y | Z | Used by |
| --- | --- | --- | --- | --- |
| ENU (world) | East | North | Up | Gazebo |
| NED (world) | North | East | Down | ArduPilot, MAVLink |
| FLU (body) | Forward | Left | Up | Gazebo `base_link` |
| FRD (body) | Forward | Right | Down | ArduPilot, AirSim body |

## Conversions

```text
ENU to NED:  (north, east, down) = (y, x, -z)
FLU to FRD:  (x, y, z)           = (x, -y, -z)
```

The vehicle model sets the same conversion for ArduPilot in `gazeboXYZToNED`. In code, use a named conversion function. Do not swap signs by hand.

`simulation/worlds/coordinate_debug.sdf` shows the Gazebo axes: red east, green north, blue up.

## Motor order

ArduCopter `FRAME_CLASS=1`, `FRAME_TYPE=1` (quad X). Seen from above, nose up:

```text
              forward

    M3 CW                M1 CCW
  front-left           front-right


    M2 CCW               M4 CW
  rear-left            rear-right

               rear
```

Links are `motor_01` to `motor_04`; joints are `rotor_01_joint` to `rotor_04_joint`. ArduPilot channels start at 0: channel 0 drives `motor_01`. Read the number, never the order in the file.

## Sensor frames

| Sensor | Frame |
| --- | --- |
| IMU (motion sensor), GPS | FLU |
| Downward range | Sensor X points down along the beam |
| Camera body | FLU |
| Camera image | Z forward, X right, Y down |
| LiDAR | X forward, Y left, Z up |

Sensor positions are set once, relative to `base_link`. State and perception data carry a frame and a timestamp. Data without them is invalid.

## Names

- SDF models: lower snake case, `icarus_` first when the name is used worldwide.
- Links and joints: lower snake case by function.
- Sensor topics: `/icarus/sensors/<sensor>`.
- Vehicle topics: `/icarus/vehicle_01/<part>/<stream>`.
