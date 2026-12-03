# Gazebo launcher

`start.py` starts Gazebo, ArduPilot and the sensor bridges, then waits for missions. Run it as `./scripts/start-sim`:

```bash
./scripts/start-sim --scenario wind_light
# second terminal, after SIMULATOR READY
./scripts/start-autonomy
```

The rest of the Gazebo code is one folder up, in `scripts/simulation/`.

Data flow, sensors and tests: [Gazebo](../../../docs/simulation/GAZEBO.md). All commands: [script map](../../README.md).
