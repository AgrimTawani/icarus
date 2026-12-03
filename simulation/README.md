# Simulation assets

Everything Icarus owns for its simulators lives here: drones, worlds, scenarios, settings and plugins. Put project changes here; leave `third_party/` as downloaded.

| Folder | Contents |
| --- | --- |
| `models/` | Drone models and meshes |
| `worlds/` | Gazebo worlds |
| `scenarios/` | Test definitions: world, wind, faults, limits ([guide](scenarios/README.md)) |
| `parameters/` | ArduPilot settings for simulation |
| `plugins/` | Gazebo plugins for motors, wind and battery; built by `scripts/bootstrap` |
| `patches/` | Changes applied to third-party simulator code |
| `airsim/` | Source of the [Icarus7 AirSim drone](airsim/vehicles/icarus7/README.md) |
| `launch/` | Gazebo window layouts |

## Rules

- Record the source, version, licence and changes of every imported file.
- The repository has no licence yet, so do not redistribute imported meshes or textures. See [third-party credits](../docs/reference/THIRD-PARTY.md).
- AirSim worlds have their own licences and are downloaded, not stored here. See [AirSim](../docs/simulation/AIRSIM.md).

Check every SDF (Gazebo model) file:

```bash
./scripts/simulation/validate_sdf.sh
```

How to fly: [Simulation](../docs/simulation/README.md).
