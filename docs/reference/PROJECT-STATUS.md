# Project status

Date: **2026-12-04**. Code: `main` at `4e79bfb`.

**Icarus flies plain-English missions from intent to landing in two simulators.** Every mission is recorded.

## Working now

| Part | State |
| --- | --- |
| Agent loop | Picks one of 23 tools, sees the result, decides again |
| Skills | Search, survey, approach, overfly and orbit, each in one call |
| Perception | Vision model and YOLO find objects. LiDAR and depth measure them |
| Local model | Qwen3.5-4B decides and answers camera questions, with no network |
| Cloud model | Any chat-completions service, by one flag. It is the default. Run so far with a stand-in server on the same laptop |
| Drone API | Checks, plans, runs and supervises each flight command |
| Autopilot | ArduPilot, in software |
| Simulators | Gazebo, and AirSim city scenes |
| Operator control | `/hold`, `/land`, `/rtl` at any time, plus approval mode |
| Recording | Every Drone API session is an episode you can replay and score |

## Measured

| What | Result | Date |
| --- | --- | --- |
| Final Gazebo mission set, local model | 5 of 5 completed | 2026-11-06 |
| AirSim: find the nearest house and orbit it | 3 of 3 completed | 2026-11-06 |
| AirSim: count houses from 30 m | Completed, 4 houses | 2026-11-06 |
| AirSim: count houses from 20 m | 0 of 2. Stopped for a tall object | 2026-11-06 |
| AirSim: search an area and count cars | 1 of 3 gave a count from a survey | 2026-11-06 |
| Median decision time | 1.1 to 2.9 s | 2026-11-06 |
| Cloud code, stand-in server: service check | All six checks passed | 2026-11-18 |
| Cloud code, stand-in server: Gazebo mission | 1 of 1 completed. Orbit within 0.12 m | 2026-11-18 |
| Unit tests | 1,325 passed | 2026-12-04 |
| GitHub checks on `4e79bfb` | Passed. They build and run unit tests; they do not fly | 2026-12-03 |

Flights ran on one laptop on mains power. Samples are small. Methods: [Evaluation](../research/EVALUATION.md).

## Next

1. Speech input.
2. A hosted AI service, checked and flown in both simulators.
3. Surveys that go around tall objects.
4. Fixes for the gaps on the [safety page](../architecture/SAFETY.md).

Full list: [Roadmap](../ROADMAP.md).

## Limits

### Scope

| Limit | Detail |
| --- | --- |
| Simulation only | No real drone, camera or flight-controller board has been used. Icarus is not approved to fly one |
| Speech-to-text not wired | Missions go in as text |
| No hosted AI service tested | The cloud model is also untested in AirSim, and when it loses its connection in a live flight |
| One autopilot, one aircraft | ArduPilot only. Gazebo flies the Icarus aircraft; AirSim cities use AirSim's generic drone |
| Custom Icarus7 AirSim drone | Flies in the AirSim Blocks test world. It has not flown an AI mission or a city world |
| Not available | Following a moving object, several drones, payload drops, tilting or zooming a camera |
| One test computer | A full install to first flight has not been repeated on a second one. Ubuntu 24.04, x86_64 only |

### In flight

| Issue | Effect |
| --- | --- |
| Surveys do not go around tall objects | They stop early. The retry is refused as too far from home |
| The 4B model's choices flip on tiny changes | Same mission, different steps. Example: 2.9 m instead of 3.0 m |
| A failure fixed by a different tool still counts | The mission ends `incomplete`. A false alarm, in the safe direction |
| "Look around" checks one view | Shallow answers |
| Unsure vision answers count as "found" | LiDAR must still measure before the drone flies to the object |
| Trees near a house can stop an orbit | A retry after a climb may also fail |
| Laptop on battery | Flights abort. Results do not count |
| Flight-safety gaps | Listed in full on the [safety page](../architecture/SAFETY.md#known-gaps) |

### Setup and tools

These come from reading the code, not from recorded failures.

| Issue | What to do |
| --- | --- |
| Default model settings contain `/home/agrim` | [Make a copy](../guides/GETTING-STARTED.md) with your paths |
| `bootstrap --profile simulation` fails its last check without llama.cpp, and cannot be rerun | [Troubleshooting](../guides/TROUBLESHOOTING.md) |
| `setup-model-runtime` picks a different model from the default settings | Set the variables in [Getting started](../guides/GETTING-STARTED.md) |
| No cloud-only install | The setup scripts still need the local model files and an NVIDIA driver |
| Provider check skips image checks on a fresh clone | The test images are not in Git. Use `--frames-dir` |
| `test-phase12-dcm-timeout` fails | It reads a result field (`counts`) that does not exist |
| `run-golden-run` fails | It uses `--runtime scripted`, which does not exist |
| Hand-started CI simulation image fails its last check | It does not download llama.cpp |
| `hardware-bench`, `hardware-flight` profiles | Reserved names. They do not run |

### Licensing

| Issue | Effect |
| --- | --- |
| No licence file ([issue #1](https://github.com/AgrimTawani/icarus/issues/1)) | Nobody has permission to reuse the code |
| YOLO supplier is AGPL-3.0 | Must be replaced or licensed before some licence choices |
| AirSim cities are CC BY-NC 4.0 | Non-commercial use only |

Details: [Third-party](THIRD-PARTY.md).
