# Mark4 V2 model

A simple 427 mm quadrotor used to test motors and landing gear. It is built from basic shapes; no third-party mesh is used.

The drone that flies missions is `akshu_compact_sitl`. Its parts and mass are in [Aircraft](../../../docs/vehicle/AIRCRAFT.md).

## Body

| Property | Value |
| --- | --- |
| Total mass | 4.343 kg |
| Centre of mass | 40 mm below the propellers |
| Inertia Ixx, Iyy, Izz | 0.0303, 0.0365, 0.0424 kg·m² (estimate) |
| Motor to motor, diagonal | 427 mm |

## Rotors

Four 20 g rotors. Blade collisions are not modelled. Positions are in metres: X forward, Y left.

| Index | Link / joint | X | Y | Turns (from above) |
| --- | --- | ---: | ---: | --- |
| 0 | `motor_01` / `rotor_01_joint` | +0.15097 | −0.15097 | Counter-clockwise |
| 1 | `motor_02` / `rotor_02_joint` | −0.15097 | +0.15097 | Counter-clockwise |
| 2 | `motor_03` / `rotor_03_joint` | +0.15097 | +0.15097 | Clockwise |
| 3 | `motor_04` / `rotor_04_joint` | −0.15097 | −0.15097 | Clockwise |

Command topic: `/icarus/vehicle_01/actuators/motor_speed`, four speeds in rad/s. The picture spins at one tenth of real speed.

| Value | Number | Source |
| --- | --- | --- |
| Top speed | 1,634.2565 rad/s (15,606 RPM) | Motor maker |
| Thrust | 1.7066574×10⁻⁵ × speed² newtons | Fitted to the maximum point, 4.648 kgf |
| Torque | 0.016 m × thrust | Gazebo default |
| Speed-up / slow-down time | 40 / 80 ms | Estimate |

70 % throttle is not 70 % speed. The flying model's [motor bridge](../../plugins/MotorBridge.cc) does that conversion.

## Tests

```bash
./scripts/simulation/validate_sdf.sh
gz sdf --inertial-stats simulation/models/mark4_v2/model.sdf
/usr/bin/python3 scripts/simulation/test_mark4_motors.py
./scripts/simulation/run_mark4_drop_test.sh
```

The motor test checks each rotor's direction, speed-up, thrust, turning effect and speed limit. Logs go to `logs/simulation/`. The drop test checks that the model settles on its legs.

Recorded results: all five motor cases passed. A 300 rad/s command spun the displayed joint at 29.80 rad/s after 200 ms. Twice the top speed was limited to 163.43 rad/s displayed. The drop test settled at 0.156 m, with no tilt.

References: [Gazebo motor model](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/multicopter_motor_model/MulticopterMotorModel.cc), [Hobbywing XRotor 3115](https://www.hobbywing.com/en/products/xrotor3115).
