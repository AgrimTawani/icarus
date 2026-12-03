# AirSim

AirSim runs Icarus inside realistic Unreal Engine worlds. It tests the whole chain, from mission to motors, against real-looking houses, streets and trees.

AirSim supplies the world, physics and sensors. Icarus still flies through the Drone API and ArduPilot. The AirSim client in Icarus only reads sensors.

## Connections

![What connects to what in AirSim](../assets/diagrams/airsim-connections.png)

| Port | Type | Purpose |
| --- | --- | --- |
| 50051 | TCP | Drone API |
| 5760 | TCP | ArduPilot MAVLink (serial port 1) |
| 14550 | UDP | ArduPilot serial port 0 sends here; the Drone API does not use it |
| 9002, 9003 | UDP | Motor and sensor exchange between ArduPilot and AirSim |
| 41451 | TCP | AirSim API (remote calls) |
| 41452 | UDP | LiDAR from the sensor bridge to the Drone API |

Sources: [stack launcher](../../scripts/simulation/airsim/start_stack.py), [sensor bridge](../../scripts/simulation/airsim/sensor_bridge.py), [city settings](../../config/simulation/airsim/settings.realistic-city.json).

ArduPilot runs as a background user service, so the computer needs a working `systemd --user`.

### Two LiDARs

ArduPilot's AirSim link stalls on large scans, so the city settings use two LiDARs:

| LiDAR | Channels | Points per second | Goes to |
| --- | --- | --- | --- |
| `Lidar1` | 8 | 10,000 | ArduPilot |
| `IcarusLidar` | 16 | 50,000 | Icarus perception |

Worlds without `IcarusLidar` use `Lidar1` for both. The bridge sends at most 5,400 points per packet, 10 times a second by default. From a larger scan it keeps evenly spaced points all the way round.

The city cameras give 640×360 colour (forward and down) and 320×180 forward depth.

### If the sensor bridge stops

`GetHealth` becomes degraded and preflight refuses with `PERCEPTION_UNAVAILABLE`. Icarus does not fly without its sensors.

## City scenes

The cities are the 25 packaged worlds of AerialVLN Simulators v2. The download is licensed **CC BY-NC 4.0**; Icarus does not redistribute it. [The fetch command](../../scripts/fetch-airvln-environments) checks the archive's SHA-256 before unpacking it into `third_party/`. Source: [AirVLN](https://github.com/AirVLN/AirVLN).

```bash
./scripts/start-airsim-realistic              # scene 6, no window
./scripts/start-airsim-realistic --gui        # Unreal window, 1280x720
./scripts/start-airsim-realistic --scene <id> # another installed scene
```

The model gets no map and no landmarks. It finds things with the camera, then LiDAR and depth measure them. Saved waypoints exist only if you set `ICARUS_WAYPOINTS_FILE`.

Scene 6 is the measured scene: find-and-orbit-the-house completed 3 of 3 flights on 2026-11-06 ([evaluation](../research/EVALUATION.md)).

## Other ways to start

| Command | Starts |
| --- | --- |
| `./scripts/start-airsim-stack --binary <file>` | Any AirSim world, with ArduPilot |
| `./scripts/start-airsim-icarus7` | The packaged Icarus7 world |
| `./scripts/start-airsim --binary <file>` | Simulator only. No ArduPilot, so no missions |

`view-airsim-camera` shows the drone's own colour and depth. `--gui` shows the Unreal window. They are different views.

Leave rendering on for any camera test. `--nullrhi` turns images off, and the launcher accepts it only together with `--no-vision`.

Each session file records the hashes of the world, settings and parameters, so a run can be traced to its exact setup.

## Which drone flies where

| World | Drone | Flown |
| --- | --- | --- |
| AirVLN cities | AirSim generic drone | Full AI missions |
| Blocks | Icarus7 | 5 m takeoff, hover, land under ArduPilot |

A packaged city cannot load a new drone, because the drone is compiled in. Icarus7 therefore needs an Unreal **source** project.

## Icarus7: the custom drone

![Chase view of the Icarus7 drone model](../assets/media/icarus7-airsim.jpg)

*Icarus7 in the Blocks world, flown here with AirSim's own controls.*

Icarus7 is the project's drone in Unreal: 3D body, spinning rotors, collision shapes, cameras, LiDAR and physics. Its mass is 4.4745 kg and its inertia comes from the same parts list as Gazebo. Code: [vehicle module](../../simulation/airsim/vehicles/icarus7/README.md).

### Build it

You need a source build of Unreal Engine 4.27, AirSim source `v1.8.0-linux`, and the drone asset project. A cold build takes about 2 hours.

```bash
UE=third_party/UnrealEngine
AS=third_party/airsim/source-v1.8.0
ENV=$AS/Unreal/Environments/Blocks

# 1. Build AirLib with Unreal's own compiler. GCC builds fail when linking the plugin.
scripts/simulation/airsim/build_airlib_libcxx.sh $UE $AS $ENV

# 2. In $UE, apply simulation/airsim/vehicles/icarus7/patches/ue4.27-chaos-stdint-linux-game.patch

# 3. Install the drone, then package the world.
./scripts/install-airsim-icarus7-module --asset-project <Icarus7_FlightControl_Review> \
  --environment-project $ENV/Blocks.uproject --airsim-source $AS
./scripts/package-airsim-icarus7-environment --ue-root $UE \
  --environment-project $ENV/Blocks.uproject --airsim-source $AS

# 4. Fly.
./scripts/start-airsim-icarus7 --gui
```

The launcher refuses a package without a matching build receipt.

Two rules the validator enforces:

- The drone's root must be a blocking `UBoxComponent`, or it falls through the ground.
- Camera parts must be `BP_PIPCamera`, or the drone crashes the simulator when it appears.

### Why it needs its own tuning

Measured on 2026-10-24: a commanded takeoff to 5 m under ArduPilot, Blocks world, one run each. The Icarus7 runs used the packaged world with the launcher's settings, on separate ports.

| Setup | Result | Hover throttle |
| --- | --- | --- |
| Generic drone, stock settings | Peak 5.9 m, holds 5.00 m | 54 % |
| Icarus7, stock settings | Climbs to 57 m at zero throttle | None |
| Icarus7, [icarus7-sitl.parm](../../config/simulation/airsim/icarus7-sitl.parm) | Peak 5.5 m, holds 5.00 m, lands, disarms | 20 % |

Icarus7 has 4.15 times more thrust than weight, so it hovers at very low throttle. Stock settings keep the minimum motor speed above that. The parameter file lowers it, and the validator checks that the file matches the thrust model.

### Use it knowing this

- The 3D body places motors at about ±176.8 mm in X and Y. The physics uses the Gazebo layout, about ±138.5 and ±173.4 mm. Do not compare the two simulators as physically identical.
- Mass and inertia are design values.
- ArduPilot's parser stops at an empty LiDAR scan and drops the fields after it. Keep `Lidar1` on (`ExternalController: true`).

Tested limits: [project status](../reference/PROJECT-STATUS.md).

## References

[AirSim settings](https://microsoft.github.io/AirSim/settings/), [AirSim image APIs](https://microsoft.github.io/AirSim/image_apis/), [ArduPilot SITL with AirSim](https://ardupilot.org/dev/docs/sitl-with-airsim.html).
