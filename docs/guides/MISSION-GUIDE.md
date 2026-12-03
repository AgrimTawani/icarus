# Mission guide

Icarus is voice first: you say what you want in plain English. Speech-to-text is not built in yet, so for now the mission is passed in as text. The model turns it into steps, one at a time, and sees the result of each
step before it picks the next. Safety rules in the Drone API can refuse or stop any step. All flights are simulated.

## Write a clear mission

| Do | Example |
| --- | --- |
| Give numbers and units | "Climb to 5 m", "orbit at 6 m", "at 2 m/s" |
| Say the order | "Take off, then face east, then land" |
| Name one target | "the nearest house", "the red car" |
| Say how to search | "turn clockwise in 30 degree steps" |
| Give size and height for counting | "a 60 by 60 m area from 30 m up" |
| Say how to end | "come home and land" |

If you leave a number out, these defaults are used:

| Thing | Default |
| --- | --- |
| Takeoff height | 3 m |
| Distance from an object | 5 m |
| Height above an object when flying over it | 3 m |
| Ground speed | 3 m/s |
| Turn speed | 30 degrees per second |
| Survey area | 60 m square |
| Survey height (from the model's instructions) | 20 m |

Source: [`default_policy.json`](../../config/dcm/default_policy.json).

Hard limits you cannot talk the drone past:

| Limit | Value |
| --- | --- |
| Height | 30 m |
| Distance from home | 100 m |
| Speed | 5 m/s across, 2.5 m/s up, 1.5 m/s down |
| Battery needed to take off | 50% |
| Closest allowed to an obstacle | 2 m while moving |

Source: [`config/safety/v1.yaml`](../../config/safety/v1.yaml). Details: [Safety](../architecture/SAFETY.md).

## Run

```bash
./scripts/dcm-fly --runtime local
./scripts/dcm-fly --runtime local --mission "Go up 3 m, face east, wait 5 s, land"
```

Without `--mission` you get a `mission>` prompt. With it, one mission runs and the program exits. A mission that has to ask
you a question cannot continue with `--mission`; use the prompt for those.

## Operator commands

**Any time** (these act at once, even while the model is thinking):

| Type | Drone does |
| --- | --- |
| `/hold` or `/stop` (also `hold`, `stop`) | Stops and holds position |
| `/land` (also `land`, `land now`) | Lands here |
| `/rtl` or `/abort` (also `rtl`, `abort`, `return home`, `return to home`, `go home`) | Returns home and lands |

Each one ends the mission. Anything else you type during a flight is thrown away.

**At the `mission>` prompt only:**

| Type | Does |
| --- | --- |
| `/state` | Prints the drone's state |
| `/prompts on` or `off` | Shows what is sent to the model |
| `/mode approval` | Asks you `[y/N]` before each flight step |
| `/mode autonomous` | Runs without asking (default) |
| `/quit` | Ends the session. A flying drone returns home first. |

When the model asks a question you see `clarification>`. Answer it, or type `cancel`.

## Outcomes

| Outcome | Meaning |
| --- | --- |
| `completed` | The model says everything was done. Icarus checks this once against the step results. |
| `incomplete` | Something failed or stopped. The message says what. |
| `rejected` | The model declined the request |
| `cancelled` | You stopped it |
| `awaiting_user` | It needs an answer |

The mission also stops after 3 failed calls in a row, the same failed call 3 times, or 64 decisions.

The program exits with 0 for completed, 2 for any other outcome or a failed recovery, 1 for missing cloud settings or a
crash, and 130 for Ctrl+C.

## Missions that were really flown

Local model, AC power, November 2026. Sources: [audit](../research/AUDIT-2026-11-06.md) and
[speed results](../research/LAYA-DECISION-SPEED-RESULTS.md). A few flights are evidence, not proof.

| World | Mission (shortened) | Result |
| --- | --- | --- |
| Gazebo | Go to about 5 m, look around for a building, fly around it once facing it, come back, land | Completed. Orbit error 0.14 m |
| Gazebo | Rotate at 30 degrees/s until you see a building, go to 5 m from it, orbit facing it | Completed. Orbit error 0.08 m |
| Gazebo | Climb to 4 m; if there are people, say how many, else come down | Completed. 4 people in the speed-test run |
| Gazebo | At 3 m look north; if there is a grey building fly a 2 by 1 m rectangle, else wait; go home | Completed |
| Gazebo | Go up 3 m, face east, wait 5 s, land | Completed |
| Gazebo | Hop up, look around, tell me what you see, land | Completed but shallow: it looked one way only |
| AirSim city | Take off to 10 m, find the nearest house, orbit at 6 m facing it, return, land | Completed 3 of 3 |
| AirSim city | Surveillance loop around the closest house | Completed after a climb and one retry |
| AirSim city | Rotate, detect, approach to 5 m, orbit | Completed in the audit |
| AirSim city | Count houses in 60 x 60 m from 30 m | Completed, 4 houses |
| AirSim city | Same from 20 m | 0 of 2: stopped for a tall object. One other run was cut off before it reported |
| AirSim city | Search the area and count cars | 5 cars once; 0 once (it turned in place instead); once aborted for clearance |
| AirSim city | Circle of 15 m radius around launch at 12 m, 2 m/s | Completed. Error 0.30 m |

One cloud-runtime flight (model served by a stand-in on the same laptop) completed the first Gazebo mission on
2026-11-18. See [Cloud API results](../research/CLOUD-API-RESULTS.md).

## What does not work

| Request | Why |
| --- | --- |
| Survey a wide area with tall objects | The survey path does not go around them. The safety layer stops the drone. |
| Follow a moving object | No such tool exists |
| Tilt or zoom a camera | Cameras are fixed |
| "Look around and describe everything" | It usually checks one view. Ask for each turn yourself. |
| "Go to the north gate" | Places need a waypoint file ([Configuration](../reference/CONFIGURATION.md)) or coordinates |
| Find buildings with YOLO | YOLO knows 80 fixed kinds, and no buildings or trees. The VLM search does that. |
| Several drones, or payload drops | Not built |
| A real drone | Not built, not approved |

**The same mission can go differently twice.** Small changes, such as 2.9 m instead of 3.0 m, can change what the
4B model picks. Try a mission more than once before you judge it.
