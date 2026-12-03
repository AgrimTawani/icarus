# Aircraft

The Icarus aircraft is a 10-inch quadrotor that carries its own AI computer, LiDAR and cameras. This page lists its parts, mass and size. Gazebo flies this design; nothing here is a purchase order or a build drawing.

Masses are part specifications and design targets. Weigh the real parts before building. Machine-readable source: [vehicle_components.json](../../config/simulation/vehicle_components.json).

## At a glance

| Property | Value |
| --- | --- |
| Type | X quadrotor, ArduPilot (stretched: wider than long) |
| Takeoff mass | 4.4745 kg (limit 4.5 kg) |
| Motor to motor, diagonal | 443.8 mm |
| Motor spacing, left to right | 346.8 mm |
| Motor spacing, front to back | 277.0 mm |
| Propellers | 254 mm (10 inch), three blades |
| Closest gap between propeller discs | About 23 mm |
| Overall height, legs to LiDAR | 301 mm (3D model) |
| Battery | 6S 10 Ah, 222 Wh |
| Thrust to weight at 70 % throttle | 2.19 to 1 |
| Estimated flight time | 8 to 11 minutes |

## Parts and mass

| Part | Mass (kg) | Size or note |
| --- | ---: | --- |
| Arms and centre body | 0.350 | Design target |
| Motors: 4 × Hobbywing XRotor 3115 900 KV | 0.500 | 125 g each |
| Propellers: 4 × HQ 10×4.5×3 | 0.080 | 20 g each; two each way |
| ESC and motor wires: Hobbywing XRotor FPV G2 65 A 4-in-1 | 0.150 | 55 × 55 × 12 mm |
| Battery: 6S 10,000 mAh LiPo, 30C or more | 1.350 | 180 × 75 × 55 mm |
| AI computer: Jetson T5000 128 GB with carrier and cooling | 0.900 | Limit; 140 × 100 × 34 mm |
| Flight controller: Pixhawk 6X Pro and Mini Baseboard | 0.0765 | 72.8 × 43.4 × 44.3 mm |
| GPS and compass: Holybro H-RTK ZED-F9P/RM3100 | 0.117 | 78 × 78 × 22 mm |
| LiDAR: Livox MID-360 | 0.265 | 65 × 65 × 60 mm |
| Forward camera: Intel RealSense D435i | 0.072 | 90 × 25 × 25 mm |
| Downward camera: Logitech BRIO 4K | 0.065 | 102 × 27 × 26.5 mm |
| Motion and range sensor: ARK Flow MR | 0.019 | 30 × 30 × 14 mm |
| Regulators and data wires | 0.250 | Design target |
| Mounts and landing gear | 0.250 | Design target |
| Fasteners and glue | 0.030 | Design target |
| **Total** | **4.4745** | |

The builder adds up mass, centre of gravity and inertia from this list. Nothing is copied by hand.

| Result | Value |
| --- | --- |
| Centre of gravity (forward, left, up) | 5.2 mm, −1.5 mm, −52.0 mm |
| Inertia Ixx, Iyy, Izz | 0.0357, 0.0379, 0.0444 kg·m² |
| Inertia Ixy, Ixz, Iyz | −0.00064, −0.00164, 0.00064 kg·m² |

Source: [mass_properties.json](../../simulation/models/akshu_compact_sitl/mass_properties.json).

## Motor positions

Metres from the origin: X forward, Y left. Motor numbers: [coordinate frames](../simulation/COORDINATE-FRAMES.md#motor-order).

| Motor | X | Y | Turns |
| --- | ---: | ---: | --- |
| 1 front right | 0.1385 | −0.1734 | Counter-clockwise |
| 2 rear left | −0.1385 | 0.1734 | Counter-clockwise |
| 3 front left | 0.1385 | 0.1734 | Clockwise |
| 4 rear right | −0.1385 | −0.1734 | Clockwise |

## Thrust

From the motor maker's sea-level test with this propeller:

| Throttle | Thrust, one motor | Thrust, all four | Thrust to weight |
| ---: | ---: | ---: | ---: |
| 40 % | 761 g | 3.044 kgf | 0.68 |
| 50 % | 1,336 g | 5.344 kgf | 1.19 |
| 60 % | 1,871 g | 7.484 kgf | 1.67 |
| 70 % (working limit) | 2,451 g | 9.804 kgf | 2.19 |
| 100 % (short test only) | 4,648 g | 18.592 kgf | 4.15 |

- Hover needs about 1,119 g per motor, near 46 % throttle.
- Full power is 15,606 RPM and 61.6 A per motor. The 70 % limit uses 25.7 A. The ESC is rated for 65 A per motor.
- Hover uses about 0.8 kW. With 70 W for the AI computer and 80 % of the battery, that gives 8 to 11 minutes.

## Computer

The flying computer is the Jetson T5000 module: 100 × 87 × 15.29 mm, 350 g before carrier and cooling, in its 70 W mode. The whole assembly must stay under 900 g.

The developer kit (about 243 × 112 × 57 mm, 1.94 kg) is for desk work. It does not fit.

## Layout

- **Body:** one thin electronics bay, battery underneath, cut-corner plates.
- **Arms and landing legs:** from a supplied Mark4-style frame.
- **LiDAR:** top front. **GPS:** rear. **Flight controller:** centre, arrow forward.
- **Forward camera:** nose. **Downward camera and range sensor:** underneath.
- **Battery:** 180 × 75 mm tray. Slide it to balance the drone.

The combined model is [icarus_compact_mm.stl](../../simulation/models/akshu_compact/icarus_compact_mm.stl), in millimetres, X forward. It shows size and layout. Do not print it as one part, and do not work out mass from it.

Sensor positions and how each is simulated: [Gazebo](../simulation/GAZEBO.md#sensors).

## Design rules for a build

| Rule | Limit |
| --- | --- |
| Ready-to-fly mass | At most 4.5 kg |
| Computer assembly | At most 900 g; runs 70 W without overheating or resetting |
| Centre of gravity | Within 5 mm of centre (sideways and forward), below the propellers |
| Blade to body gap | At least 15 mm when parts bend |
| Centre body strength | At least 2.5 times the drone's weight, plus turning loads |
| Arm thickness | 7 mm carbon target |
| Motor test | A thrust stand matches the table and passes a heat test |
| Measured values | Real mass, balance and inertia replace the design values |

The listed design puts the centre of gravity 5.2 mm forward; adjust the battery to meet the 5 mm rule. If a rule fails, change the aircraft. Tuning the controller does not fix it.

## Other models

| Model | What it is |
| --- | --- |
| `akshu_compact` | Same body without flight physics, for sensor tests |
| `akshu_compact_sitl` | The drone Gazebo flies |
| [`mark4_v2`](../../simulation/models/mark4_v2/README.md) | Simple 427 mm model for motor and drop tests |
| `akshu_icarus_v1` | Static taller packaging study, 353 mm high |
| Icarus7 | The [AirSim version](../simulation/AIRSIM.md#icarus7-the-custom-drone) |

## Sources

[Jetson Thor overview](https://developer.nvidia.com/blog/introducing-nvidia-jetson-thor-the-ultimate-platform-for-physical-ai/) ·
[Jetson power modes](https://docs.nvidia.com/jetson/archives/r39.2.1/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonThor.html) ·
[Jetson datasheet](https://developer.nvidia.com/embedded/downloads) ·
[XRotor 3115](https://www.hobbywing.com/en/products/xrotor3115) ·
[Pixhawk 6X Pro](https://docs.holybro.com/autopilot/pixhawk-6x-pro/technical-specification) ·
[H-RTK](https://docs.holybro.com/gps-and-rtk-system/zed-f9p-h-rtk-series/specification) ·
[MID-360](https://www.livoxtech.com/mid-360/specs) ·
[D435i](https://www.intel.com/content/www/us/en/products/sku/190004/intel-realsense-depth-camera-d435i/specifications.html) ·
[BRIO](https://www.logitech.com/content/dam/logitech/en_us/video-collaboration/pdf/brio-datasheet.pdf) ·
[ARK Flow](https://docs.arkelectron.com/products/sensor/ark-flow) ·
[Gazebo sensors](https://gazebosim.org/docs/harmonic/sensors/) ·
[ArduPilot Gazebo plugin](https://github.com/ArduPilot/ardupilot_gazebo)
