# Project status

Date: **2026-12-03**. Version: `main` at `aef58c2`.

Icarus flies simple English missions in two simulators. **It has never flown a real drone and is not approved to.**

| Check | Result |
| --- | --- |
| GitHub CI on `aef58c2` | Passing. It builds and runs unit tests; it does not fly |
| Unit tests | 1,325 passed on 2026-11-18 |
| Latest simulator suite | 2026-11-06, local model |
| Latest flight | 2026-11-18, one Gazebo mission through the cloud code |

## Built

| Part | State |
| --- | --- |
| Drone API with guardrails, planner, safety supervisor | Built |
| Mission loop with 23 tools | Built |
| Local model (LLM and VLM in one) | Built, default model Qwen3.5-4B |
| Cloud model | Built, default choice |
| YOLO detection, object measuring with LiDAR and depth | Built |
| Gazebo and AirSim city simulation | Built |
| Flight recording and replay | Built |
| Operator commands (`/hold`, `/land`, `/rtl`) | Built |
| Custom drone in AirSim (Icarus7) | Source only. No runnable world yet |

## Tested

| What | Result |
| --- | --- |
| Gazebo missions, local model, 2026-11-06 | 5 of 5 in the final suite completed |
| AirSim house orbit | 3 of 3 |
| AirSim survey at 30 m | Completed, 4 houses |
| AirSim survey at 20 m | 0 of 2. Stopped safely |
| Cloud code with a stand-in server on the same laptop | Provider check passed; one Gazebo mission completed |

Few runs each. Details: [audit](../research/AUDIT-2026-11-06.md),
[cloud results](../research/CLOUD-API-RESULTS.md).

## Not tested

- Any real hosted AI service
- Cloud model in AirSim
- The cloud model losing its connection in a live flight
- Any real drone, camera or Pixhawk board
- The custom Icarus7 AirSim world
- Installing from scratch to a first flight on a second computer

## Known issues

| Issue | Effect |
| --- | --- |
| Surveys do not go around tall objects | They stop early. The retry is refused as too far from home |
| The 4B model's choices flip on tiny changes | Same mission, different steps |
| Some missions end `incomplete` although another tool fixed the failure | False alarm, in the safe direction |
| "Look around" checks one view | Shallow answers |
| Unsure vision answers count as "found" | LiDAR must still measure before the drone acts |
| Orbit can be stopped by trees near a house | Retry after a climb may also fail |
| Laptop on battery | Flights abort. Results do not count |
| No licence file ([issue #1](https://github.com/AgrimTawani/icarus/issues/1)) | Nobody has permission to reuse the code |
| YOLO is AGPL-3.0 | Must be replaced or licensed before some licence choices |
| Default model settings contain `/home/agrim` | Others must make a copy |
| `bootstrap --profile simulation` fails its last check without llama.cpp, and cannot be rerun | See [Troubleshooting](../guides/TROUBLESHOOTING.md) |
| `setup-model-runtime` defaults to an older model | Set the variables in [Getting started](../guides/GETTING-STARTED.md) |
| `test-phase12-dcm-timeout`, `run-golden-run` are out of date | They fail |

The install and script issues above come from reading the code. They are not recorded failures.

Next: [Roadmap](../ROADMAP.md).
