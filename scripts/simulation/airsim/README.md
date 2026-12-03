# AirSim scripts

These scripts download, start, check and stop AirSim with ArduPilot. Run them through the short commands in `scripts/`.

How AirSim fits Icarus, ports and drones: [AirSim](../../../docs/simulation/AIRSIM.md).

| Command | What it does |
| --- | --- |
| `./scripts/fetch-airsim-blocks` | Downloads the Blocks v1.8.0 test world and checks its hash |
| `./scripts/fetch-airvln-environments` | Downloads the city worlds (about 35 GB) |
| `./scripts/airsim-doctor --binary <file>` | Checks the setup; starts nothing |
| `./scripts/start-airsim-realistic [--gui] [--scene <id>]` | City world with ArduPilot |
| `./scripts/start-airsim-stack --binary <file>` | Any world with ArduPilot |
| `./scripts/start-airsim-icarus7 [--gui]` | Packaged Icarus7 world |
| `./scripts/start-airsim --binary <file>` | Simulator only, for diagnosis; no missions |
| `./scripts/airsim-smoke` | Checks connection, camera, depth, LiDAR and timestamps |
| `./scripts/view-airsim-camera` | Shows the drone's colour and depth (q, Esc or Ctrl+C to close) |
| `./scripts/start-autonomy-airsim` | Drone API |
| `./scripts/stop-airsim` | Stops the recorded AirSim session |

## Fly Blocks

```bash
./scripts/fetch-airsim-blocks
./scripts/start-airsim-stack --binary third_party/airsim/blocks-v1.8.0-linux/Blocks/LinuxNoEditor/Blocks.sh
./scripts/airsim-smoke
# second terminal
./scripts/start-autonomy-airsim
# third terminal
./scripts/run-mission --mission takeoff_hover_land --altitude 2 --hover-seconds 3
```

Save a camera view without a window:

```bash
./scripts/view-airsim-camera --no-window --frames 3 --output /tmp/airsim-camera.png
```

## Rules

- Use the `ArduCopter` vehicle type, not `SimpleFlight`.
- AirSim reads `HOME/Documents/AirSim/settings.json`. The launcher makes a private copy of the chosen settings there. A `-settings` option does not work.
- Keep rendering on for camera tests. `--nullrhi` needs `--no-vision`.
- Do not start AirSim while Gazebo is active.
- **Licence:** the city worlds are AerialVLN Simulators v2, CC BY-NC 4.0: credit required, non-commercial use only.
- The sensor client comes from AerialClaw's MIT-licensed adapter and contains no movement commands.

Icarus7 build: [module guide](../../../simulation/airsim/vehicles/icarus7/README.md).
