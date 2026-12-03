# Icarus7 AirSim drone

This module turns the Icarus7 3D project into a drone that flies in AirSim 1.8 under ArduPilot.

It adds:

- a drone class, `AIcarus7AirSimPawn`, built on AirSim's `AFlyingPawn`;
- AirSim's five required cameras;
- four spinning rotors, in order: front right, rear left, front left, rear right;
- box collision shapes for body, arms and legs (propellers do not collide);
- LiDAR, GPS, camera and downward range positions;
- the Icarus mass (4.4745 kg), inertia, propellers and thrust, selected with `"Model": "Icarus7"`;
- settings with and without a window, an installer, a validator, a packager and a launcher.

Commands reach it through the Drone API and ArduPilot, as in every other Icarus simulation.

Setup overview, tuning and flight results: [AirSim](../../../../docs/simulation/AIRSIM.md#icarus7-the-custom-drone).

## Before you build

- **Unreal Engine 4.27 from source.**
- **AirSim source** at `v1.8.0-linux`, commit `caa13182328e866564c09fdeebca89ba024bc323`.
- **The asset project**, `Icarus7_FlightControl_Review`. It is not in Git. `manifest.json` holds the hashes the installer checks.
- **A source Unreal world.** A packaged city cannot load a new drone.

Apply [the Unreal patch](patches/ue4.27-chaos-stdint-linux-game.patch) in the engine folder. Then build AirLib with Unreal's compiler; a GCC build fails when linking the plugin:

```bash
scripts/simulation/airsim/build_airlib_libcxx.sh <ue-root> <airsim-source> <world-project-folder>
```

## Install and check

```bash
./scripts/install-airsim-icarus7-module \
  --asset-project <Icarus7_FlightControl_Review> \
  --environment-project <world>/Environment.uproject \
  --airsim-source <AirSim-v1.8.0>

./scripts/validate-airsim-icarus7-module \
  --asset-project <Icarus7_FlightControl_Review> \
  --environment-project <world>/Environment.uproject \
  --airsim-source <AirSim-v1.8.0>
```

Add `--link-airsim-plugin` to the install if the world has no AirSim plugin. Do not use it to replace a plugin the world already has.

The installer checks hashes, patches only the pinned AirSim version, copies the files, and writes `.icarus7-module.json`.

Test the physics alone:

```bash
./scripts/test-airsim-icarus7-airlib --airsim-source <AirSim-v1.8.0>
```

## Package and fly

```bash
./scripts/package-airsim-icarus7-environment \
  --ue-root <UnrealEngine-4.27> \
  --environment-project <world>/Environment.uproject \
  --airsim-source <AirSim-v1.8.0>

./scripts/start-airsim-icarus7 --gui
```

Packaging writes `icarus7-build.json`. The launcher refuses a world without it, or one that changed since.

## Know this

- The 3D body places motors at about ±176.8 mm in X and Y; the physics uses about ±138.5 and ±173.4 mm. The two layouts are not the same.
- Mass and inertia are design values. The power coefficient keeps Gazebo's torque ratio; it is not a measured propeller curve.
- Sensor positions come from `UnrealFinalReopen.json` in the asset project.
- **Licence:** the asset project has no licence or redistribution document. Keep it out of Git until its terms are recorded.
